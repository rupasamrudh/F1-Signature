// Telemetry.cs — Pure C#, no UnityEngine. Records sim state at up to 120 Hz.
// File writing (Application.persistentDataPath) is done by TelemetryWriter in Vehicle/.
using System;
using System.Collections.Generic;
using System.Text;

namespace F1Sim.Simulation
{
    public struct TelemetryFrame
    {
        public float Time;
        public float Speed;    // km/h total
        public float Vx;       // m/s
        public float Vy;       // m/s
        public float YawRate;  // rad/s
        public float SteerAngle; // deg
        public float Throttle;
        public float Brake;
        public int   Gear;
        public float Rpm;
        public float FzFL, FzFR, FzRL, FzRR;  // N
        public float AlphaFL, AlphaFR, AlphaRL, AlphaRR;  // rad
        public float LongG;  // g
        public float LatG;   // g
        public int   AeroMode; // 0=Corner, 1=Straight
        public float PeakBrakeG; // g peak deceleration of last braking event

        // ── Phase 3 Steering & Vehicle Dynamics Telemetry ──────────────────
        // Input telemetry
        public float RawTilt;       // deg
        public float CalibTilt;     // deg (calibrated tilt angle)
        public float SteerInput;    // [-1, 1] normalized target from input device
        public float SteerOutput;   // [-1, 1] smoothed steering command

        // Steering telemetry
        public float SteerAngleReq; // deg (driver requested steer angle)
        public float SteerAngleFL;  // deg (actual FL wheel angle)
        public float SteerAngleFR;  // deg (actual FR wheel angle)
        public float MechLimit;     // deg (speed-dependent mechanical rack limit)
        public float DeltaAssist;   // deg (stability assist counter-steer angle)

        // Vehicle telemetry
        public float Beta;          // deg (body sideslip angle)

        // Tyre telemetry
        public float FyFront;       // N (total front axle lateral force)
        public float FyRear;        // N (total rear axle lateral force)
        public float MuFront;       // load-sensitive front friction coeff
        public float MuRear;        // load-sensitive rear friction coeff (+rear grip mult)
        public float SatFront;      // [0, 1] front tyre saturation ratio
        public float SatRear;       // [0, 1] rear tyre saturation ratio
    }

    public class Telemetry
    {
        readonly List<TelemetryFrame> _frames;
        readonly int   _maxFrames;
        float          _lastRecordTime;
        readonly float _interval;  // s between records

        public int   Count => _frames.Count;
        public bool  IsRecording { get; private set; }

        public Telemetry(float hz = 120f, int maxSeconds = 300)
        {
            _interval  = 1f / hz;
            _maxFrames = (int)(hz * maxSeconds);
            _frames    = new List<TelemetryFrame>(_maxFrames);
        }

        public void StartRecording()
        {
            _frames.Clear();
            _lastRecordTime = -_interval;
            IsRecording = true;
        }

        public void StopRecording() => IsRecording = false;

        public void Clear() => _frames.Clear();

        /// Call this every FixedUpdate / simulation step.
        public void Record(float time, VehicleDynamics v, float throttle, float brake,
                           float rawTilt = 0f, float calibTilt = 0f, float steerInput = 0f, float steerOutput = 0f)
        {
            if (!IsRecording) return;
            if (time - _lastRecordTime < _interval * 0.95f) return;
            if (_frames.Count >= _maxFrames) return;

            _lastRecordTime = time;
            const float g = 9.81f;
            _frames.Add(new TelemetryFrame
            {
                Time          = time,
                Speed         = v.TotalSpeedKmh,
                Vx            = v.Vx,
                Vy            = v.Vy,
                YawRate       = v.R,
                SteerAngle    = v.FinalSteerAngleDeg,
                Throttle      = throttle,
                Brake         = brake,
                Gear          = v.Gear,
                Rpm           = v.EngineRpm,
                FzFL          = v.FzFL,
                FzFR          = v.FzFR,
                FzRL          = v.FzRL,
                FzRR          = v.FzRR,
                AlphaFL       = v.Wheels[0].alphaLag,
                AlphaFR       = v.Wheels[1].alphaLag,
                AlphaRL       = v.Wheels[2].alphaLag,
                AlphaRR       = v.Wheels[3].alphaLag,
                LongG         = v.Ax / g,
                LatG          = v.LatG,
                AeroMode      = (int)v.Aero.CurrentMode,
                PeakBrakeG    = v.lastBrakingPeakDecelG,
                RawTilt       = rawTilt,
                CalibTilt     = calibTilt,
                SteerInput    = steerInput,
                SteerOutput   = steerOutput,
                SteerAngleReq = v.DriverSteerAngleDeg,
                SteerAngleFL  = v.SteerAngleFLDeg,
                SteerAngleFR  = v.SteerAngleFRDeg,
                MechLimit     = v.MechanicalSteerLimitDeg,
                DeltaAssist   = v.DeltaAssistDeg,
                Beta          = v.BetaDeg,
                FyFront       = v.FyFrontTotal,
                FyRear        = v.FyRearTotal,
                MuFront       = v.MuFront,
                MuRear        = v.MuRear,
                SatFront      = v.FrontTireSat,
                SatRear       = v.RearTireSat,
            });
        }

        static readonly string Header =
            "time,speed_kmh,vx,vy,yaw_rate,steer_deg,throttle,brake,gear,rpm," +
            "fz_fl,fz_fr,fz_rl,fz_rr,alpha_fl,alpha_fr,alpha_rl,alpha_rr," +
            "long_g,lat_g,aero_mode,peak_brake_g," +
            "raw_tilt,calib_tilt,steer_input,steer_output," +
            "steer_req_deg,steer_fl_deg,steer_fr_deg,mech_limit_deg,assist_deg," +
            "beta_deg,fy_front_n,fy_rear_n,mu_front,mu_rear,sat_front,sat_rear";

        public string ToCsv(CarParams p = null, InputParamsSnapshot? inputParams = null, string gitHash = null)
        {
            var sb = new StringBuilder();
            var inv = System.Globalization.CultureInfo.InvariantCulture;

            if (!string.IsNullOrEmpty(gitHash))
            {
                sb.AppendLine($"# GitHash={gitHash}");
            }

            if (inputParams.HasValue)
            {
                var ip = inputParams.Value;
                sb.AppendLine("# --- Effective InputParams ---");
                sb.AppendLine($"# maxTiltDeg={ip.MaxTiltDeg.ToString("F2", inv)}");
                sb.AppendLine($"# deadzoneDeg={ip.DeadzoneDeg.ToString("F2", inv)}");
                sb.AppendLine($"# steerExpo={ip.SteerExpo.ToString("F3", inv)}");
                sb.AppendLine($"# useSpeedSensitiveLock={(ip.UseSpeedSensitiveLock ? "true" : "false")}");
                sb.AppendLine($"# speedLockMinMultiplier={ip.SpeedLockMinMultiplier.ToString("F3", inv)}");
                sb.AppendLine($"# speedLockMaxKmh={ip.SpeedLockMaxKmh.ToString("F1", inv)}");
                sb.AppendLine($"# tiltFilter={ip.TiltFilter.ToString("F2", inv)}");
                sb.AppendLine($"# steerSmoothing={ip.SteerSmoothing.ToString("F2", inv)}");
                sb.AppendLine($"# autoCenter={(ip.AutoCenter ? "true" : "false")}");
                sb.AppendLine($"# autoCenterRate={ip.AutoCenterRate.ToString("F2", inv)}");
                sb.AppendLine($"# autoCenterWindowDeg={ip.AutoCenterWindowDeg.ToString("F2", inv)}");
                sb.AppendLine($"# sensitivitySlider={ip.SensitivitySlider.ToString("F1", inv)}");
                sb.AppendLine($"# invertTilt={(ip.InvertTilt ? "true" : "false")}");
                sb.AppendLine($"# controlMode={(string.IsNullOrEmpty(ip.ControlMode) ? "Tilt" : ip.ControlMode)}");
                sb.AppendLine($"# inputSettingsVersion={ip.InputSettingsVersion.ToString(inv)}");
                sb.AppendLine($"# screenOrientation={(string.IsNullOrEmpty(ip.ScreenOrientationStr) ? "Unknown" : ip.ScreenOrientationStr)}");
                sb.AppendLine($"# deviceOrientation={(string.IsNullOrEmpty(ip.DeviceOrientationStr) ? "Unknown" : ip.DeviceOrientationStr)}");
                sb.AppendLine($"# compensateScreenOrient={(ip.CompensateForScreenOrientation ? "true" : "false")}");
                sb.AppendLine($"# dirCalibSign={ip.DirCalibSign.ToString(inv)}");
                sb.AppendLine($"# dirCalibAngleDeg={ip.DirCalibAngleDeg.ToString("F2", inv)}");
                sb.AppendLine($"# dirCalibResult={(string.IsNullOrEmpty(ip.DirCalibResult) ? "NONE" : ip.DirCalibResult)}");
                sb.AppendLine("# -----------------------------");
            }

            // Header lines with effective parameters if provided
            if (p != null)
            {
                sb.AppendLine("# --- Effective CarParams ---");
                var fields = typeof(CarParams).GetFields(System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.Instance);
                foreach (var f in fields)
                {
                    object val = f.GetValue(p);
                    if (val is Array arr)
                        sb.AppendLine($"# {f.Name}={string.Join(",", (float[])arr)}");
                    else
                        sb.AppendLine($"# {f.Name}={val}");
                }
                sb.AppendLine("# ---------------------------");
            }

            sb.AppendLine(Header);
            foreach (var f in _frames)
            {
                sb.Append(f.Time.ToString("F4")); sb.Append(',');
                sb.Append(f.Speed.ToString("F2")); sb.Append(',');
                sb.Append(f.Vx.ToString("F3")); sb.Append(',');
                sb.Append(f.Vy.ToString("F3")); sb.Append(',');
                sb.Append(f.YawRate.ToString("F4")); sb.Append(',');
                sb.Append(f.SteerAngle.ToString("F2")); sb.Append(',');
                sb.Append(f.Throttle.ToString("F3")); sb.Append(',');
                sb.Append(f.Brake.ToString("F3")); sb.Append(',');
                sb.Append(f.Gear); sb.Append(',');
                sb.Append(f.Rpm.ToString("F0")); sb.Append(',');
                sb.Append(f.FzFL.ToString("F0")); sb.Append(',');
                sb.Append(f.FzFR.ToString("F0")); sb.Append(',');
                sb.Append(f.FzRL.ToString("F0")); sb.Append(',');
                sb.Append(f.FzRR.ToString("F0")); sb.Append(',');
                sb.Append(f.AlphaFL.ToString("F4")); sb.Append(',');
                sb.Append(f.AlphaFR.ToString("F4")); sb.Append(',');
                sb.Append(f.AlphaRL.ToString("F4")); sb.Append(',');
                sb.Append(f.AlphaRR.ToString("F4")); sb.Append(',');
                sb.Append(f.LongG.ToString("F3")); sb.Append(',');
                sb.Append(f.LatG.ToString("F3")); sb.Append(',');
                sb.Append(f.AeroMode.ToString()); sb.Append(',');
                sb.Append(f.PeakBrakeG.ToString("F2")); sb.Append(',');
                sb.Append(f.RawTilt.ToString("F1")); sb.Append(',');
                sb.Append(f.CalibTilt.ToString("F1")); sb.Append(',');
                sb.Append(f.SteerInput.ToString("F3")); sb.Append(',');
                sb.Append(f.SteerOutput.ToString("F3")); sb.Append(',');
                sb.Append(f.SteerAngleReq.ToString("F2")); sb.Append(',');
                sb.Append(f.SteerAngleFL.ToString("F2")); sb.Append(',');
                sb.Append(f.SteerAngleFR.ToString("F2")); sb.Append(',');
                sb.Append(f.MechLimit.ToString("F2")); sb.Append(',');
                sb.Append(f.DeltaAssist.ToString("F3")); sb.Append(',');
                sb.Append(f.Beta.ToString("F2")); sb.Append(',');
                sb.Append(f.FyFront.ToString("F0")); sb.Append(',');
                sb.Append(f.FyRear.ToString("F0")); sb.Append(',');
                sb.Append(f.MuFront.ToString("F3")); sb.Append(',');
                sb.Append(f.MuRear.ToString("F3")); sb.Append(',');
                sb.Append(f.SatFront.ToString("F3")); sb.Append(',');
                sb.AppendLine(f.SatRear.ToString("F3"));
            }
            return sb.ToString();
        }

        /// Subset of frames as a CSV for a specific time window.
        public string ToCsv(float tStart, float tEnd)
        {
            var sb = new StringBuilder();
            sb.AppendLine(Header);
            foreach (var f in _frames)
            {
                if (f.Time < tStart || f.Time > tEnd) continue;
                sb.Append(f.Time.ToString("F4")); sb.Append(',');
                sb.Append(f.Speed.ToString("F2")); sb.Append(',');
                sb.AppendLine(f.Gear.ToString());
            }
            return sb.ToString();
        }

        public IReadOnlyList<TelemetryFrame> Frames => _frames;
    }
}

