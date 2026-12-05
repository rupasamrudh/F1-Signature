// DiagnosticTelemetry.cs — Pure C#, no UnityEngine.
// Preallocated zero-allocation ring buffer for synchronized 120 Hz physics, variable-rate input, and MARK telemetry.
using System;
using System.Globalization;
using System.Text;

namespace F1Sim.Simulation
{
    public enum DiagnosticRecordKind : byte
    {
        Input   = 0,
        Physics = 1,
        Mark    = 2
    }

    public struct InputParamsSnapshot
    {
        public float MaxTiltDeg;
        public float DeadzoneDeg;
        public float SteerExpo;
        public bool  UseSpeedSensitiveLock;
        public float SpeedLockMinMultiplier;
        public float SpeedLockMaxKmh;
        public float TiltFilter;
        public float SteerSmoothing;
        public bool  AutoCenter;
        public float AutoCenterRate;
        public float AutoCenterWindowDeg;
        public float SensitivitySlider;
        public bool  InvertTilt;
        public string ControlMode;
        public int   InputSettingsVersion;
        public string ScreenOrientationStr;
        public string DeviceOrientationStr;
        public bool  CompensateForScreenOrientation;
        public int   DirCalibSign;
        public float DirCalibAngleDeg;
        public string DirCalibResult;
    }

    public static class OrientationTelemetryCodec
    {
        public const byte OrientUnknown            = 0;
        public const byte OrientPortrait           = 1;
        public const byte OrientPortraitUpsideDown = 2;
        public const byte OrientLandscapeLeft      = 3;
        public const byte OrientLandscapeRight     = 4;
        public const byte OrientFaceUp             = 5;
        public const byte OrientFaceDown           = 6;
        public const byte OrientInputSystemOnly    = 7;

        public const byte DirResultNone           = 0;
        public const byte DirResultAutoNormal     = 1;
        public const byte DirResultAutoInverted   = 2;
        public const byte DirResultTimeoutKept    = 3;
        public const byte DirResultManualOverride = 4;

        public static string DecodeOrientation(byte code) => code switch
        {
            OrientPortrait           => "Portrait",
            OrientPortraitUpsideDown => "PortraitUpsideDown",
            OrientLandscapeLeft      => "LandscapeLeft",
            OrientLandscapeRight     => "LandscapeRight",
            OrientFaceUp             => "FaceUp",
            OrientFaceDown           => "FaceDown",
            OrientInputSystemOnly    => "InputSystemOnly",
            _                        => "Unknown"
        };

        public static string DecodeDirResult(byte code) => code switch
        {
            DirResultAutoNormal     => "AUTO_NORMAL",
            DirResultAutoInverted   => "AUTO_INVERTED",
            DirResultTimeoutKept    => "TIMEOUT_KEPT",
            DirResultManualOverride => "MANUAL_OVERRIDE",
            _                       => "NONE"
        };
    }

    public struct DiagnosticSample
    {
        public DiagnosticRecordKind Kind;
        public int    Sequence;
        public double Timestamp;
        public float  Dt;

        // ── Input fields (valid when Kind == Input) ────────────────────────
        public float RawAccX;
        public float RawAccY;
        public float RawAccZ;
        public float FilteredGravX;
        public float FilteredGravY;
        public float FilteredGravZ;
        public float RawBankDeg;
        public float RollDeg;
        public float OffsetDeg;
        public float RelTiltDeg;
        public float SteerTarget;
        public float SteerOutput;
        public byte  AutoCenterActive;
        public byte  ControlMode; // 0 = Tilt, 1 = Touch
        public byte  ThrottlePressed;
        public float ThrottleTouchX;
        public float ThrottleTouchY;
        public byte  BrakePressed;
        public float BrakeTouchX;
        public float BrakeTouchY;
        public float RawThrottle;
        public float RawBrake;
        public byte  InvertTilt;
        public float MaxTiltDeg;
        public float DeadzoneDeg;
        public float SteerExpo;
        public int   InputSettingsVersion;
        public byte  ScreenOrientationCode;
        public byte  DeviceOrientationCode;
        public byte  CompensateScreenOrient;
        public sbyte DirCalibSign;
        public float DirCalibAngleDeg;
        public byte  DirCalibResultCode;

        // ── Physics, Tyre, Suspension & Track fields (valid when Kind == Physics)
        public float DriverSteerDeg;
        public float SteerFLDeg;
        public float SteerFRDeg;
        public float DeltaAssistDeg;
        public float MechLimitDeg;
        public float Vx;
        public float Vy;
        public float YawRate;
        public float BetaDeg;
        public float LatG;
        public byte  SpinYawDampActive;
        public float SlipFLDeg;
        public float SlipFRDeg;
        public float SlipRLDeg;
        public float SlipRRDeg;
        public float FyFL;
        public float FyFR;
        public float FyRL;
        public float FyRR;
        public float FzFL;
        public float FzFR;
        public float FzRL;
        public float FzRR;
        public float GroundHeightFL;
        public float GroundHeightFR;
        public float GroundHeightRL;
        public float GroundHeightRR;
        public float ChassisRollDeg;
        public float TrackS_m;
        public float TrackLateralOffset_m;
        public byte  TrackSurface; // 0=Asphalt, 1=Kerb, 2=Gravel, 3=Grass, 4=Pitlane
    }

    public sealed class DiagnosticTelemetry
    {
        public const int DefaultCapacity = 65536; // ~364s (> 6 minutes) at 120 Hz physics + 60 Hz input

        readonly DiagnosticSample[] _buffer;
        int  _writeIndex;
        int  _count;
        int  _sequence;
        long _totalWritten;
        long _droppedCount;

        public bool   IsRecording    { get; private set; }
        public int    Capacity       => _buffer.Length;
        public int    Count          => _count;
        public long   TotalWritten   => _totalWritten;
        public long   DroppedCount   => _droppedCount;
        public bool   Overflowed     => _droppedCount > 0;
        public string RecordingId    { get; private set; } = string.Empty;
        public string BuildRevision  { get; private set; } = string.Empty;
        public string GitHash        { get; private set; } = string.Empty;
        public InputParamsSnapshot InputParams { get; private set; }

        public DiagnosticTelemetry(int capacity = DefaultCapacity)
        {
            if (capacity < 1) capacity = 1;
            _buffer = new DiagnosticSample[capacity];
        }

        public void StartRecording(string recordingId, string buildRevision, string gitHash = "", InputParamsSnapshot inputParams = default)
        {
            RecordingId   = recordingId ?? string.Empty;
            BuildRevision = buildRevision ?? string.Empty;
            GitHash       = gitHash ?? string.Empty;
            InputParams   = inputParams;
            _writeIndex   = 0;
            _count        = 0;
            _sequence     = 0;
            _totalWritten = 0;
            _droppedCount = 0;
            IsRecording   = true;
        }

        public void StopRecording()
        {
            IsRecording = false;
        }

        public void Clear()
        {
            IsRecording   = false;
            _writeIndex   = 0;
            _count        = 0;
            _sequence     = 0;
            _totalWritten = 0;
            _droppedCount = 0;
        }

        void Push(ref DiagnosticSample sample)
        {
            sample.Sequence = _sequence++;
            _buffer[_writeIndex] = sample;
            _writeIndex++;
            if (_writeIndex >= _buffer.Length)
                _writeIndex = 0;

            _totalWritten++;
            if (_count < _buffer.Length)
            {
                _count++;
            }
            else
            {
                _droppedCount++;
            }
        }

        public void RecordMark(double timestamp)
        {
            if (!IsRecording) return;
            DiagnosticSample s = default;
            s.Kind      = DiagnosticRecordKind.Mark;
            s.Timestamp = timestamp;
            s.Dt        = 0f;
            Push(ref s);
        }

        public void RecordInput(
            double timestamp,
            float dt,
            float rawAccX,
            float rawAccY,
            float rawAccZ,
            float filteredGravX,
            float filteredGravY,
            float filteredGravZ,
            float rawBankDeg,
            float rollDeg,
            float offsetDeg,
            float relTiltDeg,
            float steerTarget,
            float steerOutput,
            bool autoCenterActive,
            byte controlMode,
            bool throttlePressed = false,
            float throttleTouchX = -1f,
            float throttleTouchY = -1f,
            bool brakePressed = false,
            float brakeTouchX = -1f,
            float brakeTouchY = -1f,
            float rawThrottle = 0f,
            float rawBrake = 0f,
            bool invertTilt = false,
            float maxTiltDeg = TiltInputMath.DefaultMaxTiltDeg,
            float deadzoneDeg = TiltInputMath.DefaultDeadzoneDeg,
            float steerExpo = TiltInputMath.DefaultSteerExpo,
            int inputSettingsVersion = TiltInputMath.CurrentInputSettingsVersion,
            byte screenOrientationCode = 0,
            byte deviceOrientationCode = 0,
            bool compensateForScreenOrientation = true,
            sbyte dirCalibSign = 0,
            float dirCalibAngleDeg = 0f,
            byte dirCalibResultCode = 0)
        {
            if (!IsRecording) return;

            DiagnosticSample s = default;
            s.Kind                   = DiagnosticRecordKind.Input;
            s.Timestamp              = timestamp;
            s.Dt                     = dt;
            s.RawAccX                = rawAccX;
            s.RawAccY                = rawAccY;
            s.RawAccZ                = rawAccZ;
            s.FilteredGravX          = filteredGravX;
            s.FilteredGravY          = filteredGravY;
            s.FilteredGravZ          = filteredGravZ;
            s.RawBankDeg             = rawBankDeg;
            s.RollDeg                = rollDeg;
            s.OffsetDeg              = offsetDeg;
            s.RelTiltDeg             = relTiltDeg;
            s.SteerTarget            = steerTarget;
            s.SteerOutput            = steerOutput;
            s.AutoCenterActive       = autoCenterActive ? (byte)1 : (byte)0;
            s.ControlMode            = controlMode;
            s.ThrottlePressed        = throttlePressed ? (byte)1 : (byte)0;
            s.ThrottleTouchX         = throttleTouchX;
            s.ThrottleTouchY         = throttleTouchY;
            s.BrakePressed           = brakePressed ? (byte)1 : (byte)0;
            s.BrakeTouchX            = brakeTouchX;
            s.BrakeTouchY            = brakeTouchY;
            s.RawThrottle            = rawThrottle;
            s.RawBrake               = rawBrake;
            s.InvertTilt             = invertTilt ? (byte)1 : (byte)0;
            s.MaxTiltDeg             = maxTiltDeg;
            s.DeadzoneDeg            = deadzoneDeg;
            s.SteerExpo              = steerExpo;
            s.InputSettingsVersion   = inputSettingsVersion;
            s.ScreenOrientationCode  = screenOrientationCode;
            s.DeviceOrientationCode  = deviceOrientationCode;
            s.CompensateScreenOrient = compensateForScreenOrientation ? (byte)1 : (byte)0;
            s.DirCalibSign           = dirCalibSign;
            s.DirCalibAngleDeg       = dirCalibAngleDeg;
            s.DirCalibResultCode     = dirCalibResultCode;

            Push(ref s);
        }

        public void RecordPhysics(
            double timestamp,
            float dt,
            VehicleDynamics v,
            float trackS_m = 0f,
            float trackLatOffset_m = 0f,
            byte trackSurface = 0)
        {
            if (!IsRecording || v == null) return;

            const float Rad2Deg = 180f / MathF.PI;
            DiagnosticSample s = default;
            s.Kind                 = DiagnosticRecordKind.Physics;
            s.Timestamp            = timestamp;
            s.Dt                   = dt;
            s.DriverSteerDeg       = v.DriverSteerAngleDeg;
            s.SteerFLDeg           = v.SteerFLDeg;
            s.SteerFRDeg           = v.SteerFRDeg;
            s.DeltaAssistDeg       = v.DeltaAssistDeg;
            s.MechLimitDeg         = v.MechanicalSteerLimitDeg;
            s.Vx                   = v.Vx;
            s.Vy                   = v.Vy;
            s.YawRate              = v.R;
            s.BetaDeg              = v.BetaDeg;
            s.LatG                 = v.LatG;
            s.SpinYawDampActive    = v.SpinYawDampingActive ? (byte)1 : (byte)0;
            s.SlipFLDeg            = v.Wheels[0].alphaLag * Rad2Deg;
            s.SlipFRDeg            = v.Wheels[1].alphaLag * Rad2Deg;
            s.SlipRLDeg            = v.Wheels[2].alphaLag * Rad2Deg;
            s.SlipRRDeg            = v.Wheels[3].alphaLag * Rad2Deg;
            s.FyFL                 = v.FyFL;
            s.FyFR                 = v.FyFR;
            s.FyRL                 = v.FyRL;
            s.FyRR                 = v.FyRR;
            s.FzFL                 = v.FzFL;
            s.FzFR                 = v.FzFR;
            s.FzRL                 = v.FzRL;
            s.FzRR                 = v.FzRR;
            s.GroundHeightFL       = v.GroundHeightFL;
            s.GroundHeightFR       = v.GroundHeightFR;
            s.GroundHeightRL       = v.GroundHeightRL;
            s.GroundHeightRR       = v.GroundHeightRR;
            s.ChassisRollDeg       = v.RollDeg;
            s.TrackS_m             = trackS_m;
            s.TrackLateralOffset_m = trackLatOffset_m;
            s.TrackSurface         = trackSurface;

            Push(ref s);
        }

        public bool TryGetSample(int chronologicalIndex, out DiagnosticSample sample)
        {
            if (chronologicalIndex < 0 || chronologicalIndex >= _count)
            {
                sample = default;
                return false;
            }
            int oldest = (_count < _buffer.Length) ? 0 : _writeIndex;
            int idx = (oldest + chronologicalIndex) % _buffer.Length;
            sample = _buffer[idx];
            return true;
        }

        public string ExportCsv()
        {
            var sb = new StringBuilder(Math.Max(2048, _count * 256));
            ExportCsv(sb);
            return sb.ToString();
        }

        static string SurfaceToString(byte code) => code switch
        {
            0 => "Asphalt",
            1 => "Kerb",
            2 => "Gravel",
            3 => "Grass",
            4 => "Pitlane",
            _ => "Unknown"
        };

        public void ExportCsv(StringBuilder sb)
        {
            var inv = CultureInfo.InvariantCulture;
            sb.Append("# RecordingId=").Append(RecordingId)
              .Append(",GitHash=").Append(GitHash)
              .Append(",BuildRevision=").Append(BuildRevision.Replace('\n', ' ').Replace('\r', ' '))
              .Append(",Capacity=").Append(_buffer.Length.ToString(inv))
              .Append(",ExportedCount=").Append(_count.ToString(inv))
              .Append(",TotalWritten=").Append(_totalWritten.ToString(inv))
              .Append(",DroppedCount=").Append(_droppedCount.ToString(inv))
              .AppendLine();

            var ip = InputParams;
            sb.Append("# InputParams: ")
              .Append("maxTiltDeg=").Append(ip.MaxTiltDeg.ToString("F2", inv))
              .Append(",deadzoneDeg=").Append(ip.DeadzoneDeg.ToString("F2", inv))
              .Append(",steerExpo=").Append(ip.SteerExpo.ToString("F3", inv))
              .Append(",useSpeedSensitiveLock=").Append(ip.UseSpeedSensitiveLock ? "true" : "false")
              .Append(",speedLockMinMultiplier=").Append(ip.SpeedLockMinMultiplier.ToString("F3", inv))
              .Append(",speedLockMaxKmh=").Append(ip.SpeedLockMaxKmh.ToString("F1", inv))
              .Append(",tiltFilter=").Append(ip.TiltFilter.ToString("F2", inv))
              .Append(",steerSmoothing=").Append(ip.SteerSmoothing.ToString("F2", inv))
              .Append(",autoCenter=").Append(ip.AutoCenter ? "true" : "false")
              .Append(",autoCenterRate=").Append(ip.AutoCenterRate.ToString("F2", inv))
              .Append(",autoCenterWindowDeg=").Append(ip.AutoCenterWindowDeg.ToString("F2", inv))
              .Append(",sensitivitySlider=").Append(ip.SensitivitySlider.ToString("F1", inv))
              .Append(",invertTilt=").Append(ip.InvertTilt ? "true" : "false")
              .Append(",controlMode=").Append(string.IsNullOrEmpty(ip.ControlMode) ? "Tilt" : ip.ControlMode)
              .Append(",inputSettingsVersion=").Append(ip.InputSettingsVersion.ToString(inv))
              .Append(",screenOrientation=").Append(string.IsNullOrEmpty(ip.ScreenOrientationStr) ? "Unknown" : ip.ScreenOrientationStr.Replace(',', '_'))
              .Append(",deviceOrientation=").Append(string.IsNullOrEmpty(ip.DeviceOrientationStr) ? "Unknown" : ip.DeviceOrientationStr.Replace(',', '_'))
              .Append(",compensateScreenOrient=").Append(ip.CompensateForScreenOrientation ? "true" : "false")
              .Append(",dirCalibSign=").Append(ip.DirCalibSign.ToString(inv))
              .Append(",dirCalibAngleDeg=").Append(ip.DirCalibAngleDeg.ToString("F2", inv))
              .Append(",dirCalibResult=").Append(string.IsNullOrEmpty(ip.DirCalibResult) ? "NONE" : ip.DirCalibResult.Replace(',', '_'))
              .AppendLine();

            // 69 columns total (4 common + 33 input + 31 physics + 1 mark)
            sb.AppendLine(
                "RecordType,Sequence,Timestamp_s,Dt_s," +
                "RawAccX,RawAccY,RawAccZ,FilteredGravX,FilteredGravY,FilteredGravZ,RawBankDeg,RollDeg,OffsetDeg,RelTiltDeg,SteerTarget,SteerOutput,AutoCenterActive,ControlMode," +
                "ThrottlePressed,ThrottleTouchX,ThrottleTouchY,BrakePressed,BrakeTouchX,BrakeTouchY,RawThrottle,RawBrake,InvertTilt,MaxTiltDeg,DeadzoneDeg,SteerExpo,InputSettingsVersion," +
                "ScreenOrientation,DeviceOrientation,CompensateScreenOrient,DirCalibSign,DirCalibAngleDeg,DirCalibResult," +
                "DriverSteerDeg,SteerFLDeg,SteerFRDeg,DeltaAssistDeg,MechLimitDeg,Vx_mps,Vy_mps,YawRate_radps,BetaDeg,LatG,SpinYawDampActive," +
                "SlipFLDeg,SlipFRDeg,SlipRLDeg,SlipRRDeg,FyFL_N,FyFR_N,FyRL_N,FyRR_N,FzFL_N,FzFR_N,FzRL_N,FzRR_N," +
                "GroundHeightFL_m,GroundHeightFR_m,GroundHeightRL_m,GroundHeightRR_m,ChassisRollDeg," +
                "TrackS_m,TrackLateralOffset_m,TrackSurface,MarkLabel");

            int oldest = (_count < _buffer.Length) ? 0 : _writeIndex;
            int[] sortedIndices = new int[_count];
            for (int i = 0; i < _count; i++)
                sortedIndices[i] = (oldest + i) % _buffer.Length;

            // Chronological ordering at export time with deterministic tie-breaking:
            // (Timestamp ascending, RecordKind Input -> Physics -> Mark, Sequence ascending).
            // Never drops samples or modifies original timestamps.
            Array.Sort(sortedIndices, (a, b) =>
            {
                int cmp = _buffer[a].Timestamp.CompareTo(_buffer[b].Timestamp);
                if (cmp != 0) return cmp;
                cmp = ((byte)_buffer[a].Kind).CompareTo((byte)_buffer[b].Kind);
                if (cmp != 0) return cmp;
                return _buffer[a].Sequence.CompareTo(_buffer[b].Sequence);
            });

            for (int i = 0; i < _count; i++)
            {
                int idx = sortedIndices[i];
                ref readonly DiagnosticSample s = ref _buffer[idx];

                string recType = s.Kind == DiagnosticRecordKind.Input ? "INPUT"
                               : (s.Kind == DiagnosticRecordKind.Physics ? "PHYSICS" : "MARK");

                sb.Append(recType).Append(',')
                  .Append(s.Sequence.ToString(inv)).Append(',')
                  .Append(s.Timestamp.ToString("F6", inv)).Append(',')
                  .Append(s.Dt.ToString("F6", inv)).Append(',');

                if (s.Kind == DiagnosticRecordKind.Input)
                {
                    sb.Append(s.RawAccX.ToString("F5", inv)).Append(',')
                      .Append(s.RawAccY.ToString("F5", inv)).Append(',')
                      .Append(s.RawAccZ.ToString("F5", inv)).Append(',')
                      .Append(s.FilteredGravX.ToString("F5", inv)).Append(',')
                      .Append(s.FilteredGravY.ToString("F5", inv)).Append(',')
                      .Append(s.FilteredGravZ.ToString("F5", inv)).Append(',')
                      .Append(s.RawBankDeg.ToString("F3", inv)).Append(',')
                      .Append(s.RollDeg.ToString("F3", inv)).Append(',')
                      .Append(s.OffsetDeg.ToString("F3", inv)).Append(',')
                      .Append(s.RelTiltDeg.ToString("F3", inv)).Append(',')
                      .Append(s.SteerTarget.ToString("F5", inv)).Append(',')
                      .Append(s.SteerOutput.ToString("F5", inv)).Append(',')
                      .Append(s.AutoCenterActive.ToString(inv)).Append(',')
                      .Append(s.ControlMode == 0 ? "Tilt" : "Touch").Append(',')
                      .Append(s.ThrottlePressed.ToString(inv)).Append(',')
                      .Append(s.ThrottleTouchX.ToString("F1", inv)).Append(',')
                      .Append(s.ThrottleTouchY.ToString("F1", inv)).Append(',')
                      .Append(s.BrakePressed.ToString(inv)).Append(',')
                      .Append(s.BrakeTouchX.ToString("F1", inv)).Append(',')
                      .Append(s.BrakeTouchY.ToString("F1", inv)).Append(',')
                      .Append(s.RawThrottle.ToString("F3", inv)).Append(',')
                      .Append(s.RawBrake.ToString("F3", inv)).Append(',')
                      .Append(s.InvertTilt.ToString(inv)).Append(',')
                      .Append(s.MaxTiltDeg.ToString("F2", inv)).Append(',')
                      .Append(s.DeadzoneDeg.ToString("F2", inv)).Append(',')
                      .Append(s.SteerExpo.ToString("F3", inv)).Append(',')
                      .Append(s.InputSettingsVersion.ToString(inv)).Append(',')
                      .Append(OrientationTelemetryCodec.DecodeOrientation(s.ScreenOrientationCode)).Append(',')
                      .Append(OrientationTelemetryCodec.DecodeOrientation(s.DeviceOrientationCode)).Append(',')
                      .Append(s.CompensateScreenOrient.ToString(inv)).Append(',')
                      .Append(s.DirCalibSign.ToString(inv)).Append(',')
                      .Append(s.DirCalibAngleDeg.ToString("F2", inv)).Append(',')
                      .Append(OrientationTelemetryCodec.DecodeDirResult(s.DirCalibResultCode));

                    // 31 empty physics columns + 1 empty MarkLabel
                    sb.Append(",,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,");
                }
                else if (s.Kind == DiagnosticRecordKind.Physics)
                {
                    // 33 empty input columns
                    sb.Append(",,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,")
                      .Append(s.DriverSteerDeg.ToString("F4", inv)).Append(',')
                      .Append(s.SteerFLDeg.ToString("F4", inv)).Append(',')
                      .Append(s.SteerFRDeg.ToString("F4", inv)).Append(',')
                      .Append(s.DeltaAssistDeg.ToString("F4", inv)).Append(',')
                      .Append(s.MechLimitDeg.ToString("F4", inv)).Append(',')
                      .Append(s.Vx.ToString("F4", inv)).Append(',')
                      .Append(s.Vy.ToString("F4", inv)).Append(',')
                      .Append(s.YawRate.ToString("F5", inv)).Append(',')
                      .Append(s.BetaDeg.ToString("F4", inv)).Append(',')
                      .Append(s.LatG.ToString("F4", inv)).Append(',')
                      .Append(s.SpinYawDampActive.ToString(inv)).Append(',')
                      .Append(s.SlipFLDeg.ToString("F4", inv)).Append(',')
                      .Append(s.SlipFRDeg.ToString("F4", inv)).Append(',')
                      .Append(s.SlipRLDeg.ToString("F4", inv)).Append(',')
                      .Append(s.SlipRRDeg.ToString("F4", inv)).Append(',')
                      .Append(s.FyFL.ToString("F2", inv)).Append(',')
                      .Append(s.FyFR.ToString("F2", inv)).Append(',')
                      .Append(s.FyRL.ToString("F2", inv)).Append(',')
                      .Append(s.FyRR.ToString("F2", inv)).Append(',')
                      .Append(s.FzFL.ToString("F2", inv)).Append(',')
                      .Append(s.FzFR.ToString("F2", inv)).Append(',')
                      .Append(s.FzRL.ToString("F2", inv)).Append(',')
                      .Append(s.FzRR.ToString("F2", inv)).Append(',')
                      .Append(s.GroundHeightFL.ToString("F5", inv)).Append(',')
                      .Append(s.GroundHeightFR.ToString("F5", inv)).Append(',')
                      .Append(s.GroundHeightRL.ToString("F5", inv)).Append(',')
                      .Append(s.GroundHeightRR.ToString("F5", inv)).Append(',')
                      .Append(s.ChassisRollDeg.ToString("F4", inv)).Append(',')
                      .Append(s.TrackS_m.ToString("F2", inv)).Append(',')
                      .Append(s.TrackLateralOffset_m.ToString("F3", inv)).Append(',')
                      .Append(SurfaceToString(s.TrackSurface)).Append(',');
                }
                else // MARK
                {
                    // 33 input + 31 physics = 64 empty columns, then MarkLabel
                    sb.Append(",,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,USER_MARK");
                }
                sb.AppendLine();
            }
        }
    }
}
