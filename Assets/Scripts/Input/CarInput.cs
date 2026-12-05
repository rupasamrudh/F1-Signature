using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.EnhancedTouch;

[DisallowMultipleComponent]
public class CarInput : MonoBehaviour
{
    public float Steer, Throttle, Brake; // Steer: +1 = right

    [Header("Version")]
    public const int CURRENT_INPUT_VERSION = F1Sim.Simulation.TiltInputMath.CurrentInputSettingsVersion;
    public int inputParamsVersion;

    const string KeyInputSettingsVersion = "F1Sig_InputSettingsVersion";
    const string KeyInputSettingsBlob    = "F1Sig_InputSettingsBlob";

    public enum ControlMode { Tilt, Touch }

    [Header("Control Mode")]
    public ControlMode controlMode = ControlMode.Tilt;

    [Header("Tilt & Steering Configuration")]
    public bool useTilt = true;
    public float maxTiltDeg = F1Sim.Simulation.TiltInputMath.DefaultMaxTiltDeg;     // 40 deg full lock at default slider level 5 (range 55..25 deg)
    public float deadzoneDeg = F1Sim.Simulation.TiltInputMath.DefaultDeadzoneDeg;   // 2.5 deg deadzone
    public float steerSmoothing = 120.0f;  // Low-latency steering output filter rate (s^-1)
    public float tiltFilter = 45.0f;       // 3-axis accelerometer low-pass filter rate (s^-1, <50ms total latency)
    public float minPlaneG = 0.08f;
    public float steerExpo = F1Sim.Simulation.TiltInputMath.DefaultSteerExpo;       // 1.50 response exponent
    public bool invertTilt = false;
    public float calibrationDelay = 3f;

    [Header("Sensitivity Slider (0 to 10)")]
    [Range(0, 10)]
    public float sensitivitySlider = F1Sim.Simulation.TiltInputMath.DefaultSensitivitySlider; // Level 5 default -> 40 deg (0=55 deg Less, 10=25 deg More)

    [Header("Speed-Sensitive Steering Lock Curve")]
    public bool useSpeedSensitiveLock = false;   // Disabled in input layer: VehicleDynamics handles grip limits directly
    public float speedLockMinMultiplier = 1.0f;  // Full command authority at speed so player can carry speed in corners
    public float speedLockMaxKmh = 320f;

    [Header("Tilt Auto-Center")]
    public bool autoCenter = true;
    public float autoCenterRate = 2f;       // deg/s
    public float autoCenterWindowDeg = 8f;  // |relDeg| must be below this

    [Header("Touch Steer Rates")]
    public float touchSteerAttackRate = 4.0f;   // Smooth turn-in rate (s^-1)
    public float touchSteerReleaseRate = 14.0f; // Rapid auto-centering release rate (s^-1)
    float touchSteerCurrent = 0f;
    bool isTouchSteeringLeft = false;
    bool isTouchSteeringRight = false;

    [Header("Pedals")]
    public bool showZones = true;
    [Range(0.08f, 0.40f)] public float pedalWidthRatio = 0.22f;
    [Range(0.15f, 0.60f)] public float pedalHeightRatio = 0.40f;
    [Range(0.05f, 0.35f)] public float brakeWidthRatio = 0.15f;
    [Range(0.10f, 0.50f)] public float brakeHeightRatio = 0.30f;
    [Range(0.01f, 0.50f)] public float pedalOpacity = 0.22f;
    [Range(0.02f, 0.80f)] public float pedalActiveOpacity = 0.55f;

    // State
    Vector3 lastAcc;
    Vector3 gravXYZ;
    bool tiltSeeded, calibrated;
    bool isTiltValid;
    float validContinuousTimer;
    float rawBankDeg, rollDeg, offsetDeg, relDeg, calibrateAt, steerTarget;
    float autoCenterTimer;
    Rect brakeZone, throttleZone;

    // Phase 3 Telemetry Exposures
    public float RawRollDeg => rollDeg;
    public float OffsetDeg => offsetDeg;
    public float RelDeg => relDeg;
    public float SteerTarget => steerTarget;
    public bool  IsCalibrated => calibrated;

    // Phase 2E.2 / 2E.2.2 Diagnostic Telemetry Exposures (read-only)
    public float RawAccX => lastAcc.x;
    public float RawAccY => lastAcc.y;
    public float RawAccZ => lastAcc.z;
    public float FilteredGravX => gravXYZ.x;
    public float FilteredGravY => gravXYZ.y;
    public float FilteredGravZ => gravXYZ.z;
    public float RawBankDeg => rawBankDeg;
    public float RawThrottle { get; private set; }
    public float RawBrake { get; private set; }
    public bool  ThrottlePressed { get; private set; }
    public float ThrottleTouchX { get; private set; }
    public float ThrottleTouchY { get; private set; }
    public bool  BrakePressed { get; private set; }
    public float BrakeTouchX { get; private set; }
    public float BrakeTouchY { get; private set; }
    public bool  AutoCenterActive { get; private set; }
    internal F1Sim.Simulation.DiagnosticTelemetry DiagRecorder;

    public F1Sim.Simulation.InputParamsSnapshot GetInputParamsSnapshot()
    {
        return new F1Sim.Simulation.InputParamsSnapshot
        {
            MaxTiltDeg                    = maxTiltDeg,
            DeadzoneDeg                   = deadzoneDeg,
            SteerExpo                     = steerExpo,
            UseSpeedSensitiveLock         = useSpeedSensitiveLock,
            SpeedLockMinMultiplier        = speedLockMinMultiplier,
            SpeedLockMaxKmh               = speedLockMaxKmh,
            TiltFilter                    = tiltFilter,
            SteerSmoothing                = steerSmoothing,
            AutoCenter                    = autoCenter,
            AutoCenterRate                = autoCenterRate,
            AutoCenterWindowDeg           = autoCenterWindowDeg,
            SensitivitySlider             = sensitivitySlider,
            InvertTilt                    = invertTilt,
            ControlMode                   = controlMode == ControlMode.Tilt ? "Tilt" : "Touch",
            InputSettingsVersion          = CURRENT_INPUT_VERSION,
            ScreenOrientationStr          = GetSafeScreenOrientationStr(),
            DeviceOrientationStr          = GetSafeDeviceOrientationStr(gravXYZ),
            CompensateForScreenOrientation = GetCompensateForScreenOrientation(),
            DirCalibSign                  = _dirCalibSign,
            DirCalibAngleDeg              = _dirCalibAngleDeg,
            DirCalibResult                = F1Sim.Simulation.OrientationTelemetryCodec.DecodeDirResult(_dirCalibResultCode)
        };
    }

    // Button Rects and hit detection state
    private Rect rectMode;
    private Rect rectCalibrate;
    private Rect rectSensMinus;
    private Rect rectSensLabel;
    private Rect rectSensPlus;
    private Rect rectInvert;
    private Rect rectZones;
    private Rect rectResetInput;
    private float _calibFeedbackTimer = 0f;
    private float _calibConfirmTimer = 0f;
    private float _calibTimeoutTimer = 0f;
    private string _calibTimeoutText = "";
    private float _settingsNoticeTimer = 0f;
    private string _settingsNoticeText = "";
    private int _lastButtonActionFrame = -1;
    private bool _directionCalibrated = false;
    private int  _dirCalibSign = 0;
    private float _dirCalibAngleDeg = 0f;
    private byte _dirCalibResultCode = F1Sim.Simulation.OrientationTelemetryCodec.DirResultNone;
    readonly F1Sim.Simulation.HoldToToggleButton _invertHoldGuard =
        new F1Sim.Simulation.HoldToToggleButton(F1Sim.Simulation.TiltInputMath.InvertHoldDurationSeconds);
    readonly F1Sim.Simulation.TiltDirectionCalibrator _dirCalibrator =
        new F1Sim.Simulation.TiltDirectionCalibrator();

    // Driving Controls: Pit Limiter & DRS Buttons
    public Rect pitLimiterZone;
    public Rect drsZone;
    public Rect pitLimiterGuiRect;
    public Rect drsGuiRect;

    // Reference to CarController & dedicated MobileDrivingHUD
    CarController ctrl;
    MobileDrivingHUD drivingHud;
    bool _kbUpPending, _kbDownPending;

    public MobileDrivingHUD DrivingHud => drivingHud;

    public bool ConsumeUpshiftRequest()
    {
        bool r = (drivingHud != null && drivingHud.ConsumeUpshiftRequest()) || _kbUpPending;
        _kbUpPending = false;
        return r;
    }

    public bool ConsumeDownshiftRequest()
    {
        bool r = (drivingHud != null && drivingHud.ConsumeDownshiftRequest()) || _kbDownPending;
        _kbDownPending = false;
        return r;
    }

    void Awake()
    {
        // Purge legacy tune keys if present
        if (PlayerPrefs.HasKey("F1Sig_Tune_MaxTilt"))
        {
            PlayerPrefs.DeleteKey("F1Sig_Tune_MaxTilt");
            PlayerPrefs.DeleteKey("F1Sig_Tune_HiSpdMult");
            PlayerPrefs.DeleteKey("F1Sig_Tune_Expo");
            PlayerPrefs.DeleteKey("F1Sig_Tune_Smoothing");
            PlayerPrefs.DeleteKey("F1Sig_Tune_Deadzone");
        }

        int savedVersion = PlayerPrefs.GetInt(KeyInputSettingsVersion, 0);
        string savedBlob = PlayerPrefs.GetString(KeyInputSettingsBlob, string.Empty);
        var loaded = F1Sim.Simulation.TiltInputSettings.LoadFromBlob(savedBlob, out bool blobReset);

        bool sceneMismatch = inputParamsVersion != CURRENT_INPUT_VERSION;
        bool prefMismatch  = savedVersion != CURRENT_INPUT_VERSION || blobReset;

        if (prefMismatch || sceneMismatch)
        {
            string notice = $"Input settings updated to v{CURRENT_INPUT_VERSION} defaults (40° lock, 2.5° dz, 1.5 expo)";
            Debug.LogWarning($"[CarInput] Input settings mismatch (prefs v{savedVersion}, scene v{inputParamsVersion}, expected v{CURRENT_INPUT_VERSION}). Resetting to defaults.");
            ResetInputSettingsToDefaults(showNotice: true, notice: notice);

            var c = GetComponent<CarController>();
            if (c != null) c.ShowResetBanner();
        }
        else
        {
            controlMode         = loaded.ControlMode == 1 ? ControlMode.Touch : ControlMode.Tilt;
            useTilt             = (controlMode == ControlMode.Tilt);
            sensitivitySlider   = loaded.SensitivitySlider;
            UpdateMaxTiltFromSlider();
            deadzoneDeg         = loaded.DeadzoneDeg;
            steerExpo           = loaded.SteerExpo;
            invertTilt          = loaded.InvertTilt;
            showZones           = loaded.ShowZones;
            _directionCalibrated = loaded.DirectionCalibrated;
            _dirCalibSign       = loaded.DirectionCalibSign;
            _dirCalibAngleDeg   = loaded.DirectionCalibAngleDeg;
            _dirCalibResultCode = !_directionCalibrated
                ? F1Sim.Simulation.OrientationTelemetryCodec.DirResultNone
                : (_dirCalibSign == 0
                    ? F1Sim.Simulation.OrientationTelemetryCodec.DirResultTimeoutKept
                    : (invertTilt ? F1Sim.Simulation.OrientationTelemetryCodec.DirResultAutoInverted : F1Sim.Simulation.OrientationTelemetryCodec.DirResultAutoNormal));
            steerSmoothing      = 120.0f;
            tiltFilter          = 45.0f;
        }
    }

    public void SaveInputSettings()
    {
        var s = new F1Sim.Simulation.TiltInputSettings
        {
            InputSettingsVersion   = CURRENT_INPUT_VERSION,
            ControlMode            = controlMode == ControlMode.Touch ? 1 : 0,
            SensitivitySlider      = sensitivitySlider,
            MaxTiltDeg             = maxTiltDeg,
            DeadzoneDeg            = deadzoneDeg,
            SteerExpo              = steerExpo,
            InvertTilt             = invertTilt,
            ShowZones              = showZones,
            DirectionCalibrated    = _directionCalibrated,
            DirectionCalibSign     = _dirCalibSign,
            DirectionCalibAngleDeg = _dirCalibAngleDeg
        };

        PlayerPrefs.SetInt(KeyInputSettingsVersion, CURRENT_INPUT_VERSION);
        PlayerPrefs.SetString(KeyInputSettingsBlob, s.ToBlob());
        PlayerPrefs.SetInt("F1Sig_ControlMode", (int)controlMode);
        PlayerPrefs.SetFloat("F1Sig_SteerSensSlider", sensitivitySlider);
        PlayerPrefs.SetInt("F1Sig_InvertTilt", invertTilt ? 1 : 0);
        PlayerPrefs.SetInt("F1Sig_ShowZones", showZones ? 1 : 0);
        PlayerPrefs.Save();
    }

    public void ResetInputSettingsToDefaults(bool showNotice = true, string notice = null)
    {
        var defaults = F1Sim.Simulation.TiltInputSettings.CreateDefaults();
        controlMode            = ControlMode.Tilt;
        useTilt                = true;
        sensitivitySlider      = defaults.SensitivitySlider;
        UpdateMaxTiltFromSlider();
        deadzoneDeg            = defaults.DeadzoneDeg;
        steerExpo              = defaults.SteerExpo;
        invertTilt             = defaults.InvertTilt;
        showZones              = defaults.ShowZones;
        _directionCalibrated   = false;
        _dirCalibSign          = 0;
        _dirCalibAngleDeg      = 0f;
        _dirCalibResultCode    = F1Sim.Simulation.OrientationTelemetryCodec.DirResultNone;
        _calibConfirmTimer     = 0f;
        _calibTimeoutTimer     = 0f;
        steerSmoothing         = 120.0f;
        tiltFilter             = 45.0f;
        useSpeedSensitiveLock  = false;
        speedLockMinMultiplier = 1.0f;
        speedLockMaxKmh        = 320f;
        minPlaneG              = 0.08f;
        calibrationDelay       = 3f;
        autoCenter             = true;
        autoCenterRate         = 2f;
        autoCenterWindowDeg    = 8f;
        touchSteerAttackRate   = 4.0f;
        touchSteerReleaseRate  = 14.0f;
        inputParamsVersion     = CURRENT_INPUT_VERSION;
        _invertHoldGuard.Reset();

        SaveInputSettings();

        if (showNotice)
        {
            _settingsNoticeText  = string.IsNullOrEmpty(notice)
                ? "Input settings reset to defaults (40° lock, dz 2.5°, expo 1.5, Inv OFF)"
                : notice;
            _settingsNoticeTimer = 4.5f;
        }
    }

    /// <summary>
    /// Monotonic mapping from slider [0, 10] -> maxTiltDeg [55, 25]:
    ///   0 (Less steering) -> 55 deg | 5 (Default) -> 40 deg | 10 (More steering) -> 25 deg.
    /// Formula: maxTiltDeg(s) = 55 - 3 * clamp(s, 0, 10).
    /// Deadzone remains independent at 2.5 deg.
    /// </summary>
    public void UpdateMaxTiltFromSlider()
    {
        maxTiltDeg = F1Sim.Simulation.TiltInputMath.SliderToMaxTiltDeg(sensitivitySlider);
    }

    void OnEnable()
    {
        Screen.orientation = ScreenOrientation.LandscapeLeft;
        Screen.sleepTimeout = SleepTimeout.NeverSleep;
        Application.targetFrameRate = 60;
        if (!EnhancedTouchSupport.enabled) EnhancedTouchSupport.Enable();
        if (Accelerometer.current != null) InputSystem.EnableDevice(Accelerometer.current);
    }

    void Start()
    {
        calibrateAt = Time.time + calibrationDelay;
        ctrl = GetComponent<CarController>();
        drivingHud = GetComponent<MobileDrivingHUD>();
        if (drivingHud == null)
        {
            drivingHud = gameObject.AddComponent<MobileDrivingHUD>();
        }

        // First launch in Tilt mode runs the guided 2-step calibration (Hold level -> Tilt RIGHT down)
        if (!_directionCalibrated && controlMode == ControlMode.Tilt && Accelerometer.current != null)
        {
            StartGuidedCalibration();
        }
    }

    public void StartGuidedCalibration()
    {
        calibrated = false;
        autoCenterTimer = 0f;
        steerTarget = 0f;
        _calibConfirmTimer = 0f;
        _calibTimeoutTimer = 0f;
        _dirCalibrator.Start(invertTilt);
    }

    public void Calibrate()
    {
        offsetDeg = rollDeg;
        calibrated = true;
        _calibFeedbackTimer = 1.2f;
    }

    public void ToggleControlMode()
    {
        if (_lastButtonActionFrame == Time.frameCount) return;
        _lastButtonActionFrame = Time.frameCount;

        controlMode = (controlMode == ControlMode.Tilt) ? ControlMode.Touch : ControlMode.Tilt;
        useTilt = (controlMode == ControlMode.Tilt);
        _invertHoldGuard.Reset();
        if (controlMode == ControlMode.Touch && _dirCalibrator.IsActive)
            _dirCalibrator.Cancel();
        else if (controlMode == ControlMode.Tilt && !_directionCalibrated && Accelerometer.current != null)
            StartGuidedCalibration();
        SaveInputSettings();
    }

    public void OnCalibratePressed()
    {
        if (_lastButtonActionFrame == Time.frameCount) return;
        _lastButtonActionFrame = Time.frameCount;
        StartGuidedCalibration();
    }

    public void OnSensMinusPressed()
    {
        if (_lastButtonActionFrame == Time.frameCount) return;
        _lastButtonActionFrame = Time.frameCount;

        sensitivitySlider = Mathf.Clamp(sensitivitySlider - 1f, 0f, 10f);
        UpdateMaxTiltFromSlider();
        if (controlMode != ControlMode.Tilt)
        {
            touchSteerAttackRate = Mathf.Lerp(2.5f, 5.0f, sensitivitySlider / 10f);
        }
        SaveInputSettings();
    }

    public void OnSensPlusPressed()
    {
        if (_lastButtonActionFrame == Time.frameCount) return;
        _lastButtonActionFrame = Time.frameCount;

        sensitivitySlider = Mathf.Clamp(sensitivitySlider + 1f, 0f, 10f);
        UpdateMaxTiltFromSlider();
        if (controlMode != ControlMode.Tilt)
        {
            touchSteerAttackRate = Mathf.Lerp(2.5f, 5.0f, sensitivitySlider / 10f);
        }
        SaveInputSettings();
    }

    public void OnResetInputSettingsPressed()
    {
        if (_lastButtonActionFrame == Time.frameCount) return;
        _lastButtonActionFrame = Time.frameCount;
        ResetInputSettingsToDefaults(showNotice: true, notice: "Input settings reset to defaults (40° lock, dz 2.5°, expo 1.5, Inv OFF)");
        if (Accelerometer.current != null) StartGuidedCalibration();
    }

    public void ToggleInvertTilt()
    {
        if (_lastButtonActionFrame == Time.frameCount) return;
        _lastButtonActionFrame = Time.frameCount;

        invertTilt = !invertTilt;
        _dirCalibResultCode = F1Sim.Simulation.OrientationTelemetryCodec.DirResultManualOverride;
        SaveInputSettings();
        _settingsNoticeText  = invertTilt
            ? "Manual override: Tilt Invert ON (tilting opposite direction)"
            : "Manual override: Tilt Invert OFF (normal direction)";
        _settingsNoticeTimer = 3.5f;
    }

    public void ToggleShowZones()
    {
        if (_lastButtonActionFrame == Time.frameCount) return;
        _lastButtonActionFrame = Time.frameCount;

        showZones = !showZones;
        SaveInputSettings();
    }

    void UpdateButtonRects(float sw, float sh)
    {
        float centerBtnX = sw * 0.5f;
        float btnY = 126f;
        float btnH = 38f;

        float wMinus = 52f, wSensLbl = 104f, wPlus = 52f, wReset = 80f;
        float gap = 6f;

        if (controlMode == ControlMode.Tilt)
        {
            float wMode = 92f, wCalib = 92f;
            float totalW = wMode + gap + wCalib + gap + wMinus + 3f + wSensLbl + 3f + wPlus + gap + wReset;
            float curX = centerBtnX - totalW * 0.5f;

            rectMode       = new Rect(curX, btnY, wMode, btnH); curX += wMode + gap;
            rectCalibrate  = new Rect(curX, btnY, wCalib, btnH); curX += wCalib + gap;
            rectSensMinus  = new Rect(curX, btnY, wMinus, btnH); curX += wMinus + 3f;
            rectSensLabel  = new Rect(curX, btnY, wSensLbl, btnH); curX += wSensLbl + 3f;
            rectSensPlus   = new Rect(curX, btnY, wPlus, btnH); curX += wPlus + gap;
            rectResetInput = new Rect(curX, btnY, wReset, btnH);
            rectZones      = Rect.zero;

            // Invert Tilt button isolated in the top strip to the left of Minimap (away from steering & pedals),
            // requiring a deliberate 0.5s press-and-hold.
            float invW = 124f;
            float invX = Mathf.Min(sw * 0.5f - 88f - invW, Mathf.Max(sw * 0.5f - 216f, 150f));
            rectInvert = new Rect(invX, 12f, invW, 38f);
        }
        else // Touch Mode
        {
            float wMode = 100f, wZones = 86f;
            float totalW = wMode + gap + wZones + gap + wMinus + 3f + wSensLbl + 3f + wPlus + gap + wReset;
            float curX = centerBtnX - totalW * 0.5f;

            rectMode       = new Rect(curX, btnY, wMode, btnH); curX += wMode + gap;
            rectZones      = new Rect(curX, btnY, wZones, btnH); curX += wZones + gap;
            rectSensMinus  = new Rect(curX, btnY, wMinus, btnH); curX += wMinus + 3f;
            rectSensLabel  = new Rect(curX, btnY, wSensLbl, btnH); curX += wSensLbl + 3f;
            rectSensPlus   = new Rect(curX, btnY, wPlus, btnH); curX += wPlus + gap;
            rectResetInput = new Rect(curX, btnY, wReset, btnH);
            rectCalibrate  = Rect.zero;

            // Keep Inv status visible on the HUD at all times
            float invW = 124f;
            float invX = Mathf.Min(sw * 0.5f - 88f - invW, Mathf.Max(sw * 0.5f - 216f, 150f));
            rectInvert = new Rect(invX, 12f, invW, 38f);
        }
    }

    private static bool HitTest(Rect r, Vector2 p, float margin = 4f)
    {
        if (r.width <= 0f || r.height <= 0f) return false;
        return p.x >= r.xMin - margin && p.x <= r.xMax + margin &&
               p.y >= r.yMin - margin && p.y <= r.yMax + margin;
    }

    private static bool HitTestCircle(Rect r, Vector2 p, float margin = 4f)
    {
        if (r.width <= 0f || r.height <= 0f) return false;
        Vector2 center = r.center;
        float radius = r.width * 0.5f + margin;
        return (p - center).sqrMagnitude <= radius * radius;
    }

    private void CheckButtonPress(Vector2 guiPos)
    {
        if (HitTest(rectMode, guiPos))
        {
            ToggleControlMode();
            return;
        }

        if (HitTest(rectResetInput, guiPos))
        {
            OnResetInputSettingsPressed();
            return;
        }

        if (controlMode == ControlMode.Tilt)
        {
            if (HitTest(rectCalibrate, guiPos)) OnCalibratePressed();
            else if (HitTest(rectSensMinus, guiPos)) OnSensMinusPressed();
            else if (HitTest(rectSensPlus, guiPos)) OnSensPlusPressed();
            // Note: rectInvert is NEVER toggled by single-tap; requires 0.5s press-and-hold in Update().
        }
        else
        {
            if (HitTest(rectZones, guiPos)) ToggleShowZones();
            else if (HitTest(rectSensMinus, guiPos)) OnSensMinusPressed();
            else if (HitTest(rectSensPlus, guiPos)) OnSensPlusPressed();
        }

        if (HitTestCircle(pitLimiterGuiRect, guiPos) && ctrl != null)
        {
            ctrl.TogglePitLimiter();
        }
        else if (HitTestCircle(drsGuiRect, guiPos) && ctrl != null)
        {
            ctrl.ToggleAero();
        }
    }

    public void ResetInput()
    {
        Steer = 0f;
        Throttle = 0f;
        Brake = 0f;
        steerTarget = 0f;
        touchSteerCurrent = 0f;
        isTouchSteeringLeft = false;
        isTouchSteeringRight = false;
        relDeg = 0f;
        autoCenterTimer = 0f;
        _kbUpPending = false;
        _kbDownPending = false;
        _invertHoldGuard.Reset();
        if (drivingHud != null) drivingHud.ResetAll();
    }

    void OnApplicationFocus(bool hasFocus)
    {
        if (!hasFocus)
        {
            Throttle = 0f;
            Brake = 0f;
            RawThrottle = 0f;
            RawBrake = 0f;
            _kbUpPending = false;
            _kbDownPending = false;
            _invertHoldGuard.Reset();
            if (drivingHud != null) drivingHud.ResetAll();
        }
    }

    void Update()
    {
        float W = Screen.width, H = Screen.height;
        if (drivingHud == null) drivingHud = GetComponent<MobileDrivingHUD>() ?? gameObject.AddComponent<MobileDrivingHUD>();
        drivingHud.UpdateLayout(W, H);
        brakeZone    = drivingHud.BrakeZone;
        throttleZone = drivingHud.ThrottleZone;

        // Circular Tactical Buttons on the Left Side (directly above Brake slider)
        float btnD = Mathf.Clamp(H * 0.15f, 64f, 96f);
        float btnGap = 12f;
        float clusterW = btnD * 2f + btnGap;
        float startX = brakeZone.x + Mathf.Max(0f, (brakeZone.width - clusterW) * 0.5f);

        pitLimiterZone = new Rect(startX, brakeZone.yMax + 12f, btnD, btnD);
        drsZone        = new Rect(startX + btnD + btnGap, brakeZone.yMax + 12f, btnD, btnD);

        pitLimiterGuiRect = ToGui(pitLimiterZone);
        drsGuiRect        = ToGui(drsZone);

        // Update pointer-captured variable pedals, discrete gear buttons & touch-steering
        drivingHud.ProcessInputs(W, H, pitLimiterZone, drsZone, controlMode == ControlMode.Touch);

        float dt = Time.deltaTime;
        if (_calibFeedbackTimer > 0f)
            _calibFeedbackTimer -= dt;
        if (_calibConfirmTimer > 0f)
            _calibConfirmTimer -= dt;
        if (_calibTimeoutTimer > 0f)
            _calibTimeoutTimer -= dt;
        if (_settingsNoticeTimer > 0f)
            _settingsNoticeTimer -= dt;

        UpdateButtonRects(W, H);

        steerTarget = 0f;
        float thrTarget = drivingHud.ThrottleValue;
        float brkTarget = drivingHud.BrakeValue;
        bool touchThrActive = drivingHud.IsThrottlePressed;
        bool touchBrkActive = drivingHud.IsBrakePressed;
        ThrottlePressed = touchThrActive;
        BrakePressed    = touchBrkActive;
        ThrottleTouchX  = drivingHud.ThrottleTouchX;
        ThrottleTouchY  = drivingHud.ThrottleTouchY;
        BrakeTouchX     = drivingHud.BrakeTouchX;
        BrakeTouchY     = drivingHud.BrakeTouchY;

        isTouchSteeringLeft  = controlMode == ControlMode.Touch && drivingHud.IsTouchSteerLeft;
        isTouchSteeringRight = controlMode == ControlMode.Touch && drivingHud.IsTouchSteerRight;

        // Route non-HUD new touches/clicks strictly to top toolbar, Pit Limiter, and DRS buttons,
        // and evaluate 0.5s press-and-hold on the isolated Invert Tilt control.
        float toolbarBandPx = Mathf.Min(170f, H * 0.35f);
        var contacts = drivingHud.ActiveContacts;
        int contactCount = drivingHud.ActiveContactCount;
        bool invHeldThisFrame = false;
        int  invHoldPointerId = F1Sim.Simulation.HoldToToggleButton.NoPointer;
        for (int i = 0; i < contactCount; i++)
        {
            var c = contacts[i];
            if (drivingHud.OwnsPointer(c.PointerId)) continue;

            Vector2 p = new Vector2(c.X, c.Y);
            Vector2 guiPos = new Vector2(p.x, H - p.y);

            if (controlMode == ControlMode.Tilt && c.IsPressed && !c.IsEnded && HitTest(rectInvert, guiPos, 2f))
            {
                if (!invHeldThisFrame || c.PointerId == _invertHoldGuard.ActivePointerId)
                {
                    invHeldThisFrame = true;
                    invHoldPointerId = c.PointerId;
                }
            }

            if (!c.IsBegan) continue;

            if (guiPos.y <= toolbarBandPx)
            {
                CheckButtonPress(guiPos);
                continue;
            }

            if (HitTestCircle(pitLimiterZone, p) && ctrl != null)
            {
                if (_lastButtonActionFrame != Time.frameCount)
                {
                    _lastButtonActionFrame = Time.frameCount;
                    ctrl.TogglePitLimiter();
                }
                continue;
            }
            if (HitTestCircle(drsZone, p) && ctrl != null)
            {
                if (_lastButtonActionFrame != Time.frameCount)
                {
                    _lastButtonActionFrame = Time.frameCount;
                    ctrl.ToggleAero();
                }
            }
        }

        if (controlMode == ControlMode.Tilt || _invertHoldGuard.IsHolding)
        {
            // Keep Inv hold operational when Tilt mode (reset cleanly if switched out)
            if (controlMode == ControlMode.Tilt && _invertHoldGuard.UpdateHold(invHeldThisFrame, invHoldPointerId, dt))
            {
                ToggleInvertTilt();
            }
            else if (controlMode != ControlMode.Tilt)
            {
                _invertHoldGuard.Reset();
            }
        }

        // Speed scaling multiplier
        float speedKmh = ctrl != null ? ctrl.SpeedKmh : 0f;
        float speedMult = 1f;
        if (useSpeedSensitiveLock)
        {
            speedMult = Mathf.Clamp(1.0f - (1.0f - speedLockMinMultiplier) * (speedKmh / speedLockMaxKmh), speedLockMinMultiplier, 1.0f);
        }

        // ── Touch Steering Mode (Real Racing 3 Touch A/B) ────────────────
        if (controlMode == ControlMode.Touch)
        {
            float targetTouch = 0f;
            if (isTouchSteeringLeft && !isTouchSteeringRight) targetTouch = -1f;
            else if (isTouchSteeringRight && !isTouchSteeringLeft) targetTouch = 1f;

            if (targetTouch != 0f)
            {
                touchSteerCurrent = Mathf.MoveTowards(touchSteerCurrent, targetTouch, touchSteerAttackRate * dt);
            }
            else
            {
                touchSteerCurrent = Mathf.MoveTowards(touchSteerCurrent, 0f, touchSteerReleaseRate * dt);
            }

            float absTouch = Mathf.Abs(touchSteerCurrent);
            float sNorm = steerExpo != 1f ? Mathf.Pow(absTouch, steerExpo) : absTouch;
            steerTarget = Mathf.Sign(touchSteerCurrent) * sNorm * speedMult;
        }

        // ── Tilt Steering Mode (3-Axis Posture-Independent Bank Angle) ────
        var acc = Accelerometer.current;
        if (acc != null)
        {
            Vector3 a = acc.acceleration.ReadValue();
            lastAcc = a;
            F1Sim.Simulation.TiltInputMath.TryComputeBankDeg(a.x, a.y, a.z, minPlaneG, out rawBankDeg);

            // Low-pass filter the full 3-axis gravity vector
            if (!tiltSeeded)
            {
                gravXYZ = a;
                tiltSeeded = true;
            }
            else
            {
                gravXYZ = Vector3.Lerp(gravXYZ, a, 1f - Mathf.Exp(-tiltFilter * dt));
            }

            // Compute posture-independent sideways bank angle from full 3-axis magnitude |g|
            isTiltValid = F1Sim.Simulation.TiltInputMath.TryComputeBankDeg(
                gravXYZ.x, gravXYZ.y, gravXYZ.z, minPlaneG, out float bankDeg);

            if (isTiltValid)
            {
                rollDeg = bankDeg;
                validContinuousTimer += dt;

                // Guided 2-step calibration (Hold level -> Tilt RIGHT side DOWN)
                if (_dirCalibrator.IsActive && controlMode == ControlMode.Tilt)
                {
                    var prevStage = _dirCalibrator.Stage;
                    bool dirFinished = _dirCalibrator.Step(true, rollDeg, dt);
                    if (prevStage == F1Sim.Simulation.TiltDirectionCalibrationStage.HoldLevel &&
                        _dirCalibrator.Stage == F1Sim.Simulation.TiltDirectionCalibrationStage.TiltRightDown)
                    {
                        offsetDeg = _dirCalibrator.NeutralOffsetDeg;
                        calibrated = true;
                    }

                    if (dirFinished)
                    {
                        if (_dirCalibrator.Stage == F1Sim.Simulation.TiltDirectionCalibrationStage.Confirmed)
                        {
                            invertTilt = _dirCalibrator.ResultInvertTilt;
                            _directionCalibrated = true;
                            _dirCalibSign = _dirCalibrator.ResultSign;
                            _dirCalibAngleDeg = _dirCalibrator.ResultAngleDeg;
                            _dirCalibResultCode = invertTilt
                                ? F1Sim.Simulation.OrientationTelemetryCodec.DirResultAutoInverted
                                : F1Sim.Simulation.OrientationTelemetryCodec.DirResultAutoNormal;
                            SaveInputSettings();
                            _calibConfirmTimer = 3.5f;
                            _calibFeedbackTimer = 1.5f;
                            _settingsNoticeText = $"Tilting right now steers right (Invert: {(invertTilt ? "ON" : "OFF")})";
                            _settingsNoticeTimer = 3.5f;
                        }
                        else if (_dirCalibrator.Stage == F1Sim.Simulation.TiltDirectionCalibrationStage.TimedOut)
                        {
                            _directionCalibrated = true;
                            _dirCalibSign = 0;
                            _dirCalibAngleDeg = 0f;
                            _dirCalibResultCode = F1Sim.Simulation.OrientationTelemetryCodec.DirResultTimeoutKept;
                            SaveInputSettings();
                            _calibTimeoutText = $"No clear tilt (>=15°) after 8s — kept Inv: {(invertTilt ? "ON" : "OFF")}";
                            _calibTimeoutTimer = 4.0f;
                            _settingsNoticeText = _calibTimeoutText;
                            _settingsNoticeTimer = 4.0f;
                        }
                    }
                }
                else
                {
                    // Standard neutral auto-calibrate fallback if needed
                    if (!calibrated && Time.time >= calibrateAt && validContinuousTimer >= 1.0f)
                    {
                        Calibrate();
                    }
                }

                relDeg = calibrated
                    ? -Mathf.DeltaAngle(offsetDeg, rollDeg) * (invertTilt ? -1f : 1f)
                    : 0f;

                // ── Auto-center: drift offsetDeg toward current roll ──────────
                if (autoCenter && calibrated && !_dirCalibrator.IsActive)
                {
                    bool condSpeed = ctrl != null && ctrl.SpeedKmh > 50f;
                    bool condLatG  = ctrl != null && Mathf.Abs(ctrl.LatG) < 0.25f;
                    bool condTilt  = Mathf.Abs(relDeg) < autoCenterWindowDeg;

                    // Also allow auto-centering if the car is stationary (e.g. stopped on grid or in pits)
                    bool condStationary = ctrl != null && ctrl.SpeedKmh < 2f && Mathf.Abs(relDeg) < autoCenterWindowDeg;

                    if ((condSpeed && condLatG && condTilt) || condStationary)
                    {
                        autoCenterTimer += dt;
                        if (autoCenterTimer >= 1.0f)
                        {
                            AutoCenterActive = true;
                            offsetDeg = Mathf.MoveTowards(offsetDeg, rollDeg, autoCenterRate * dt);
                            relDeg = -Mathf.DeltaAngle(offsetDeg, rollDeg) * (invertTilt ? -1f : 1f);
                        }
                        else
                        {
                            AutoCenterActive = false;
                        }
                    }
                    else
                    {
                        autoCenterTimer = 0f;
                        AutoCenterActive = false;
                    }
                }
                else
                {
                    AutoCenterActive = false;
                }
            }
            else
            {
                validContinuousTimer = 0f;
                autoCenterTimer = 0f;
                AutoCenterActive = false;
                relDeg = Mathf.MoveTowards(relDeg, 0f, 120f * dt);
            }

            if (controlMode == ControlMode.Tilt && useTilt && calibrated && !_dirCalibrator.IsActive)
            {
                steerTarget = F1Sim.Simulation.TiltInputMath.MapBankToSteerTarget(
                    relDeg, deadzoneDeg, maxTiltDeg, steerExpo, speedMult);
            }
        }
        else if (_dirCalibrator.IsActive)
        {
            // No accelerometer hardware present (e.g. desktop Editor without sensor)
            _dirCalibrator.Cancel();
        }

        // Keyboard fallback (for editor testing)
        bool kbThr = false, kbBrk = false;
        var kb = Keyboard.current;
        if (kb != null)
        {
            if (kb.dKey.isPressed) steerTarget =  1f;
            if (kb.aKey.isPressed) steerTarget = -1f;
            if (kb.wKey.isPressed && !touchThrActive) { thrTarget = 1f; kbThr = true; }
            if (kb.sKey.isPressed && !touchBrkActive) { brkTarget = 1f; kbBrk = true; }
            if (kb.eKey.wasPressedThisFrame || kb.upArrowKey.wasPressedThisFrame) _kbUpPending = true;
            if (kb.qKey.wasPressedThisFrame || kb.downArrowKey.wasPressedThisFrame) _kbDownPending = true;
        }

        RawThrottle = Mathf.Clamp01(thrTarget);
        RawBrake    = Mathf.Clamp01(brkTarget);

        // Smooth output to vehicle steering rack; spatial touch sliders track finger continuously without lag and zero on release
        Steer    = Mathf.Lerp(Steer,    steerTarget, 1f - Mathf.Exp(-steerSmoothing * dt));
        Throttle = kbThr ? Mathf.MoveTowards(Throttle, thrTarget, 4f * dt) : RawThrottle;
        Brake    = kbBrk ? Mathf.MoveTowards(Brake,    brkTarget, 6f * dt) : RawBrake;

        if (DiagRecorder != null && DiagRecorder.IsRecording)
        {
            DiagRecorder.RecordInput(
                Time.realtimeSinceStartupAsDouble,
                dt,
                lastAcc.x,
                lastAcc.y,
                lastAcc.z,
                gravXYZ.x,
                gravXYZ.y,
                gravXYZ.z,
                rawBankDeg,
                rollDeg,
                offsetDeg,
                relDeg,
                steerTarget,
                Steer,
                AutoCenterActive,
                controlMode == ControlMode.Tilt ? (byte)0 : (byte)1,
                ThrottlePressed,
                ThrottleTouchX,
                ThrottleTouchY,
                BrakePressed,
                BrakeTouchX,
                BrakeTouchY,
                RawThrottle,
                RawBrake,
                invertTilt,
                maxTiltDeg,
                deadzoneDeg,
                steerExpo,
                CURRENT_INPUT_VERSION,
                GetSafeScreenOrientationCode(),
                GetSafeDeviceOrientationCode(gravXYZ),
                GetCompensateForScreenOrientation(),
                (sbyte)_dirCalibSign,
                _dirCalibAngleDeg,
                _dirCalibResultCode);
        }
    }

    static byte EncodeScreenOrientation(ScreenOrientation o) => o switch
    {
        ScreenOrientation.Portrait           => F1Sim.Simulation.OrientationTelemetryCodec.OrientPortrait,
        ScreenOrientation.PortraitUpsideDown => F1Sim.Simulation.OrientationTelemetryCodec.OrientPortraitUpsideDown,
        ScreenOrientation.LandscapeLeft      => F1Sim.Simulation.OrientationTelemetryCodec.OrientLandscapeLeft,
        ScreenOrientation.LandscapeRight     => F1Sim.Simulation.OrientationTelemetryCodec.OrientLandscapeRight,
        _                                    => F1Sim.Simulation.OrientationTelemetryCodec.OrientUnknown
    };

    static byte GetSafeScreenOrientationCode() => EncodeScreenOrientation(Screen.orientation);

    static string GetSafeScreenOrientationStr() => Screen.orientation.ToString();

    static byte GetSafeDeviceOrientationCode(Vector3 acc)
    {
        try
        {
            return Input.deviceOrientation switch
            {
                DeviceOrientation.Portrait           => F1Sim.Simulation.OrientationTelemetryCodec.OrientPortrait,
                DeviceOrientation.PortraitUpsideDown => F1Sim.Simulation.OrientationTelemetryCodec.OrientPortraitUpsideDown,
                DeviceOrientation.LandscapeLeft      => F1Sim.Simulation.OrientationTelemetryCodec.OrientLandscapeLeft,
                DeviceOrientation.LandscapeRight     => F1Sim.Simulation.OrientationTelemetryCodec.OrientLandscapeRight,
                DeviceOrientation.FaceUp             => F1Sim.Simulation.OrientationTelemetryCodec.OrientFaceUp,
                DeviceOrientation.FaceDown           => F1Sim.Simulation.OrientationTelemetryCodec.OrientFaceDown,
                _                                    => F1Sim.Simulation.OrientationTelemetryCodec.OrientUnknown
            };
        }
        catch (System.InvalidOperationException)
        {
            if (Mathf.Abs(acc.z) > 0.85f) return acc.z < 0f
                ? F1Sim.Simulation.OrientationTelemetryCodec.OrientFaceUp
                : F1Sim.Simulation.OrientationTelemetryCodec.OrientFaceDown;
            if (Mathf.Abs(acc.y) >= Mathf.Abs(acc.x)) return acc.y < 0f
                ? F1Sim.Simulation.OrientationTelemetryCodec.OrientPortrait
                : F1Sim.Simulation.OrientationTelemetryCodec.OrientPortraitUpsideDown;
            return acc.x < 0f
                ? F1Sim.Simulation.OrientationTelemetryCodec.OrientLandscapeLeft
                : F1Sim.Simulation.OrientationTelemetryCodec.OrientLandscapeRight;
        }
    }

    static string GetSafeDeviceOrientationStr(Vector3 acc) =>
        F1Sim.Simulation.OrientationTelemetryCodec.DecodeOrientation(GetSafeDeviceOrientationCode(acc));

    static bool GetCompensateForScreenOrientation() =>
        InputSystem.settings != null && InputSystem.settings.compensateForScreenOrientation;

    void OnGUI()
    {
        float sw = Screen.width;
        float sh = Screen.height;
        UpdateButtonRects(sw, sh);

        // ── Top-Center Modern Toolbar (under Minimap) ─────────────────────
        // 1. Control Mode Toggle [Tilt] / [Touch]
        string modeLabel = controlMode == ControlMode.Tilt ? "MODE: TILT" : "MODE: TOUCH";
        DrawModernButton(rectMode, modeLabel, new Color(0.35f, 0.75f, 1f), false);
        if (GUI.Button(rectMode, GUIContent.none, GUIStyle.none))
        {
            ToggleControlMode();
        }

        // 2. Mode-specific buttons (always display maxTiltDeg in degrees & slider direction Less / More)
        string sensSub = $"{maxTiltDeg:0}° LOCK";
        if (controlMode == ControlMode.Tilt)
        {
            // Calibrate button
            string calibLabel = _calibFeedbackTimer > 0f ? "✓ CALIBRATED" : "CALIBRATE";
            Color calibCol = _calibFeedbackTimer > 0f ? new Color(0.2f, 1f, 0.4f) : new Color(0.75f, 0.82f, 0.95f);
            DrawModernButton(rectCalibrate, calibLabel, calibCol, _calibFeedbackTimer > 0f);
            if (GUI.Button(rectCalibrate, GUIContent.none, GUIStyle.none))
            {
                OnCalibratePressed();
            }

            // Sensitivity [- LESS] [SENS X / XX° LOCK] [+ MORE]
            DrawModernButton(rectSensMinus, "−", new Color(0.7f, 0.75f, 0.85f), false, "LESS");
            if (GUI.Button(rectSensMinus, GUIContent.none, GUIStyle.none))
            {
                OnSensMinusPressed();
            }
            DrawModernButton(rectSensLabel, $"SENS {sensitivitySlider:0} ({maxTiltDeg:0}°)", new Color(0.4f, 0.85f, 1f), false, sensSub);
            DrawModernButton(rectSensPlus, "+", new Color(0.7f, 0.75f, 0.85f), false, "MORE");
            if (GUI.Button(rectSensPlus, GUIContent.none, GUIStyle.none))
            {
                OnSensPlusPressed();
            }

            // Reset Input Settings button
            DrawModernButton(rectResetInput, "RESET", new Color(1f, 0.58f, 0.35f), false, "INPUT");
            if (GUI.Button(rectResetInput, GUIContent.none, GUIStyle.none))
            {
                OnResetInputSettingsPressed();
            }

            // Isolated Invert Tilt button (top strip left of Minimap, 0.5s press-and-hold required)
            bool holdingInv = _invertHoldGuard.IsHolding;
            float invProgress = _invertHoldGuard.HoldProgress;
            string invTitle = invertTilt ? "⚠ INV: ON" : "INV: OFF";
            string invSub = holdingInv
                ? $"HOLD {(int)Mathf.Round(invProgress * 100f)}%"
                : "HOLD 0.5s";
            Color invCol = invertTilt ? new Color(1f, 0.55f, 0.15f) : new Color(0.6f, 0.65f, 0.75f);
            DrawModernButton(rectInvert, invTitle, invCol, invertTilt || holdingInv, invSub);
            if (holdingInv && _zonePixel != null)
            {
                Color prevG = GUI.color;
                GUI.color = new Color(1f, 0.82f, 0.25f, 0.90f);
                GUI.DrawTexture(new Rect(rectInvert.x + 3f, rectInvert.yMax - 4f, (rectInvert.width - 6f) * invProgress, 3f), _zonePixel);
                GUI.color = prevG;
            }
            if (invertTilt)
            {
                Rect invBanner = new Rect(rectInvert.x, rectInvert.yMax + 4f, rectInvert.width, 20f);
                DrawModernButton(invBanner, "TILT INVERTED", new Color(1f, 0.45f, 0.15f), true);
            }
        }
        else // Touch Mode
        {
            // Zones toggle button
            DrawModernButton(rectZones, showZones ? "ZONES: ON" : "ZONES: OFF", showZones ? new Color(0.2f, 1f, 0.4f) : new Color(0.6f, 0.65f, 0.75f), showZones);
            if (GUI.Button(rectZones, GUIContent.none, GUIStyle.none))
            {
                ToggleShowZones();
            }

            // Sensitivity [- LESS] [SENS X / XX° LOCK] [+ MORE]
            DrawModernButton(rectSensMinus, "−", new Color(0.7f, 0.75f, 0.85f), false, "LESS");
            if (GUI.Button(rectSensMinus, GUIContent.none, GUIStyle.none))
            {
                OnSensMinusPressed();
            }
            DrawModernButton(rectSensLabel, $"SENS {sensitivitySlider:0} ({maxTiltDeg:0}°)", new Color(0.4f, 0.85f, 1f), false, sensSub);
            DrawModernButton(rectSensPlus, "+", new Color(0.7f, 0.75f, 0.85f), false, "MORE");
            if (GUI.Button(rectSensPlus, GUIContent.none, GUIStyle.none))
            {
                OnSensPlusPressed();
            }

            // Reset Input Settings button
            DrawModernButton(rectResetInput, "RESET", new Color(1f, 0.58f, 0.35f), false, "INPUT");
            if (GUI.Button(rectResetInput, GUIContent.none, GUIStyle.none))
            {
                OnResetInputSettingsPressed();
            }
        }

        // Always show Inv state on HUD in both Tilt (0.5s hold interactive) and Touch (status readout)
        {
            bool holdingInv = controlMode == ControlMode.Tilt && _invertHoldGuard.IsHolding;
            float invProgress = _invertHoldGuard.HoldProgress;
            string invTitle = invertTilt ? "⚠ INV: ON" : "INV: OFF";
            string invSub = controlMode == ControlMode.Tilt
                ? (holdingInv ? $"HOLD {(int)Mathf.Round(invProgress * 100f)}%" : "HOLD 0.5s")
                : "TILT ONLY";
            Color invCol = invertTilt ? new Color(1f, 0.55f, 0.15f) : new Color(0.6f, 0.65f, 0.75f);
            DrawModernButton(rectInvert, invTitle, invCol, invertTilt || holdingInv, invSub);
            if (holdingInv && _zonePixel != null)
            {
                Color prevG = GUI.color;
                GUI.color = new Color(1f, 0.82f, 0.25f, 0.90f);
                GUI.DrawTexture(new Rect(rectInvert.x + 3f, rectInvert.yMax - 4f, (rectInvert.width - 6f) * invProgress, 3f), _zonePixel);
                GUI.color = prevG;
            }
            if (invertTilt)
            {
                Rect invBanner = new Rect(rectInvert.x, rectInvert.yMax + 4f, rectInvert.width, 20f);
                DrawModernButton(invBanner, "TILT INVERTED", new Color(1f, 0.45f, 0.15f), true);
            }
        }

        // Guided 2-Step Direction Calibration Card + Progress Ring + Confirm Steering Bar
        DrawGuidedCalibrationOverlay(sw, sh);

        // Settings reset / version upgrade / Inv change notice banner
        if (_settingsNoticeTimer > 0f && !string.IsNullOrEmpty(_settingsNoticeText) &&
            !_dirCalibrator.IsActive && _calibConfirmTimer <= 0f && _calibTimeoutTimer <= 0f)
        {
            Rect noticeRect = new Rect(sw * 0.5f - 235f, 170f, 470f, 28f);
            DrawModernButton(noticeRect, _settingsNoticeText, new Color(0.25f, 0.85f, 1f), true);
        }

        // Steer HUD status readout (Cleanly shown only when Debug is ON)
        if (ctrl != null && ctrl.isDebugActive)
        {
            float hudY = 205f;
            if (controlMode == ControlMode.Tilt)
            {
                string stateText = isTiltValid ? "VALID" : "TILT INVALID";
                string calibText = calibrated ? "" : $"  HOLD LEVEL... {Mathf.Max(0f, calibrateAt - Time.time):0.0}s";
                float rawRoll = rawBankDeg;
                float steerWheelDeg = Steer * 90f; // F1 steering wheel angle (-90 to +90 deg max)
                GUI.Label(new Rect(8f, hudY, 620f, 65f),
                    $"[TILT DIAG] RawRoll: {rawRoll:+0.0;-0.0}° | FilteredRoll: {rollDeg:+0.0;-0.0}° | CalibRelTilt: {relDeg:+0.0;-0.0}° (Deadzone: {deadzoneDeg:0.0}°)\n" +
                    $"NormTarget: {steerTarget:+0.000;-0.000} | FinalSteer: {Steer:+0.000;-0.000} (Wheel: {steerWheelDeg:+0.0;-0.0}°) | MaxTilt: {maxTiltDeg:0.0}° [{stateText}]{calibText}\n" +
                    $"AccRaw: ({lastAcc.x:+0.00;-0.00}, {lastAcc.y:+0.00;-0.00}, {lastAcc.z:+0.00;-0.00}) | Grav3D: {gravXYZ.magnitude:0.00}g | SensSlider: {sensitivitySlider:0}");
            }
            else
            {
                string touchState = isTouchSteeringLeft ? "◄ TURNING LEFT" : (isTouchSteeringRight ? "TURNING RIGHT ►" : "CENTERED");
                GUI.Label(new Rect(8f, hudY, 560f, 50f),
                    $"TOUCH STEER [RR3 Touch A] — State: {touchState}\n" +
                    $"SteerCmd: {Steer:0.00}  Target: {touchSteerCurrent:0.00}  Sens: {sensitivitySlider:0}");
            }
        }

        // ── Tactical Circular Buttons on Left Side (Pit Limiter & DRS) ───
        bool isPitActive = ctrl != null && ctrl.isPitLimiterActive;
        Color pitColor = new Color(1f, 0.78f, 0.1f);
        string pitSub = isPitActive ? "<color=#FFEE55>80 ON</color>" : "80";
        DrawModernCircleButton(pitLimiterGuiRect, "PIT", pitColor, isPitActive, pitSub);
        if (GUI.Button(pitLimiterGuiRect, GUIContent.none, GUIStyle.none))
        {
            // Fallback for mouse / desktop GUI button clicks if not already toggled this frame
            if (_lastButtonActionFrame != Time.frameCount && ctrl != null)
            {
                _lastButtonActionFrame = Time.frameCount;
                ctrl.TogglePitLimiter();
            }
        }

        bool isDrsActive = ctrl != null && ctrl.IsDrsActive;
        Color drsColor = new Color(0.0f, 0.95f, 0.45f);
        string drsSub = isDrsActive ? "<color=#55FF88>OPEN</color>" : "AERO";
        DrawModernCircleButton(drsGuiRect, "DRS", drsColor, isDrsActive, drsSub);
        if (GUI.Button(drsGuiRect, GUIContent.none, GUIStyle.none))
        {
            // Fallback for mouse / desktop GUI button clicks if not already toggled this frame
            if (_lastButtonActionFrame != Time.frameCount && ctrl != null)
            {
                _lastButtonActionFrame = Time.frameCount;
                ctrl.ToggleAero();
            }
        }

        if (showZones)
        {
            Color prevColor = GUI.color;
            if (_zonePixel == null)
            {
                _zonePixel = new Texture2D(1, 1);
                _zonePixel.SetPixel(0, 0, Color.white);
                _zonePixel.Apply();
            }

            if (controlMode == ControlMode.Touch)
            {
                Rect leftSteerRect = new Rect(10f, sh * 0.35f, 100f, 60f);
                Rect rightSteerRect = new Rect(sw - 110f, sh * 0.35f, 100f, 60f);
                DrawTouchZone(leftSteerRect, isTouchSteeringLeft, "◀ STEER L", new Color(0.4f, 0.7f, 1.0f));
                DrawTouchZone(rightSteerRect, isTouchSteeringRight, "STEER R ▶", new Color(0.4f, 0.7f, 1.0f));
            }

            GUI.color = prevColor;
        }
    }

    public static void DrawModernButton(Rect r, string label, Color accent, bool active, string subLabel = null)
    {
        if (r.width <= 0f || r.height <= 0f) return;

        if (_zonePixel == null)
        {
            _zonePixel = new Texture2D(1, 1);
            _zonePixel.SetPixel(0, 0, Color.white);
            _zonePixel.Apply();
        }

        // Translucent dark glass background
        Color bgColor = active
            ? new Color(accent.r * 0.38f, accent.g * 0.38f, accent.b * 0.38f, 0.88f)
            : new Color(0.06f, 0.08f, 0.12f, 0.78f);
        GUI.color = bgColor;
        GUI.DrawTexture(r, _zonePixel);

        // Border outline
        Color borderColor = active
            ? accent
            : new Color(accent.r * 0.5f + 0.2f, accent.g * 0.5f + 0.2f, accent.b * 0.5f + 0.2f, 0.65f);
        float bw = active ? 2.5f : 1.5f;
        GUI.color = borderColor;
        GUI.DrawTexture(new Rect(r.x, r.y, r.width, bw), _zonePixel);
        GUI.DrawTexture(new Rect(r.x, r.yMax - bw, r.width, bw), _zonePixel);
        GUI.DrawTexture(new Rect(r.x, r.y, bw, r.height), _zonePixel);
        GUI.DrawTexture(new Rect(r.xMax - bw, r.y, bw, r.height), _zonePixel);

        // Text
        GUI.color = Color.white;
        if (string.IsNullOrEmpty(subLabel))
        {
            GUIStyle bStyle = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontStyle = FontStyle.Bold,
                fontSize = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.38f), 11, 15),
                richText = true
            };
            bStyle.normal.textColor = active ? Color.white : new Color(0.9f, 0.93f, 0.98f, 0.95f);
            GUI.Label(r, label, bStyle);
        }
        else
        {
            GUIStyle topStyle = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontStyle = FontStyle.Bold,
                fontSize = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.32f), 11, 14),
                richText = true
            };
            topStyle.normal.textColor = active ? Color.white : new Color(0.9f, 0.93f, 0.98f, 0.95f);
            Rect topRect = new Rect(r.x, r.y + 3f, r.width, r.height * 0.50f);
            GUI.Label(topRect, label, topStyle);

            GUIStyle subStyle = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontStyle = FontStyle.Bold,
                fontSize = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.26f), 9, 12),
                richText = true
            };
            subStyle.normal.textColor = active ? accent : new Color(0.7f, 0.75f, 0.82f, 0.85f);
            Rect botRect = new Rect(r.x, r.y + r.height * 0.46f, r.width, r.height * 0.48f);
            GUI.Label(botRect, subLabel, subStyle);
        }
    }

    static Texture2D _zonePixel;
    void DrawTouchZone(Rect r, bool active, string label, Color accent)
    {
        float fillAlpha = active ? pedalActiveOpacity : pedalOpacity;
        // Semi-transparent solid background fill
        GUI.color = new Color(accent.r * 0.25f, accent.g * 0.25f, accent.b * 0.25f, fillAlpha + 0.15f);
        GUI.DrawTexture(r, _zonePixel);

        // Highlight tint fill when pressed / active
        if (active)
        {
            GUI.color = new Color(accent.r, accent.g, accent.b, fillAlpha);
            GUI.DrawTexture(r, _zonePixel);
        }

        // Clean border outline
        float borderAlpha = active ? 0.90f : 0.65f;
        GUI.color = new Color(accent.r, accent.g, accent.b, borderAlpha);
        float bw = 2.5f;
        GUI.DrawTexture(new Rect(r.x, r.y, r.width, bw), _zonePixel);
        GUI.DrawTexture(new Rect(r.x, r.yMax - bw, r.width, bw), _zonePixel);
        GUI.DrawTexture(new Rect(r.x, r.y, bw, r.height), _zonePixel);
        GUI.DrawTexture(new Rect(r.xMax - bw, r.y, bw, r.height), _zonePixel);

        // Clear high-contrast pedal badge label
        GUIStyle labelStyle = new GUIStyle(GUI.skin.label)
        {
            fontSize = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.18f), 12, 22),
            alignment = TextAnchor.MiddleCenter,
            fontStyle = FontStyle.Bold
        };
        labelStyle.normal.textColor = active ? Color.white : new Color(accent.r, accent.g, accent.b, 0.95f);
        GUI.color = Color.white;
        GUI.Label(r, label, labelStyle);
    }

    static Texture2D _circleTex;
    public static void DrawModernCircleButton(Rect r, string label, Color accent, bool active, string subLabel = null)
    {
        if (r.width <= 0f || r.height <= 0f) return;

        if (_circleTex == null)
        {
            _circleTex = CreateCircleTexture(128);
        }

        // 1. Outer Border Ring
        Color borderColor = active
            ? accent
            : new Color(accent.r * 0.55f + 0.2f, accent.g * 0.55f + 0.2f, accent.b * 0.55f + 0.2f, 0.80f);
        GUI.color = borderColor;
        GUI.DrawTexture(r, _circleTex);

        // 2. Inner Circular Fill (inset by border width)
        float bw = active ? 3.0f : 2.0f;
        Rect innerRect = new Rect(r.x + bw, r.y + bw, r.width - 2f * bw, r.height - 2f * bw);
        Color bgColor = active
            ? new Color(accent.r * 0.45f, accent.g * 0.45f, accent.b * 0.45f, 0.92f)
            : new Color(0.06f, 0.08f, 0.12f, 0.82f);
        GUI.color = bgColor;
        GUI.DrawTexture(innerRect, _circleTex);

        // 3. Central Typography
        GUI.color = Color.white;
        if (string.IsNullOrEmpty(subLabel))
        {
            GUIStyle bStyle = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontStyle = FontStyle.Bold,
                fontSize = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.32f), 11, 16),
                richText = true
            };
            bStyle.normal.textColor = active ? Color.white : new Color(0.92f, 0.95f, 0.98f, 0.95f);
            GUI.Label(r, label, bStyle);
        }
        else
        {
            GUIStyle topStyle = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontStyle = FontStyle.Bold,
                fontSize = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.26f), 11, 15),
                richText = true
            };
            topStyle.normal.textColor = active ? Color.white : new Color(0.92f, 0.95f, 0.98f, 0.95f);
            Rect topRect = new Rect(r.x, r.y + r.height * 0.16f, r.width, r.height * 0.36f);
            GUI.Label(topRect, label, topStyle);

            GUIStyle subStyle = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontStyle = FontStyle.Bold,
                fontSize = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.20f), 9, 12),
                richText = true
            };
            subStyle.normal.textColor = active ? accent : new Color(0.70f, 0.75f, 0.82f, 0.85f);
            Rect botRect = new Rect(r.x, r.y + r.height * 0.48f, r.width, r.height * 0.34f);
            GUI.Label(botRect, subLabel, subStyle);
        }
    }

    static Texture2D CreateCircleTexture(int size)
    {
        var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
        float radius = size * 0.5f;
        Vector2 center = new Vector2(radius - 0.5f, radius - 0.5f);
        Color[] cols = new Color[size * size];

        for (int y = 0; y < size; y++)
        {
            for (int x = 0; x < size; x++)
            {
                float d = Vector2.Distance(new Vector2(x, y), center);
                if (d < radius - 1.2f)
                {
                    cols[y * size + x] = Color.white;
                }
                else if (d <= radius)
                {
                    float a = Mathf.Clamp01(radius - d);
                    cols[y * size + x] = new Color(1f, 1f, 1f, a);
                }
                else
                {
                    cols[y * size + x] = Color.clear;
                }
            }
        }
        tex.SetPixels(cols);
        tex.Apply();
        return tex;
    }

    Rect ToGui(Rect z) =>
        new Rect(z.x, Screen.height - z.yMax, z.width, z.height);

    void DrawGuidedCalibrationOverlay(float sw, float sh)
    {
        if (!_dirCalibrator.IsActive && _calibConfirmTimer <= 0f && _calibTimeoutTimer <= 0f)
            return;

        if (_zonePixel == null)
        {
            _zonePixel = new Texture2D(1, 1);
            _zonePixel.SetPixel(0, 0, Color.white);
            _zonePixel.Apply();
        }

        float cardW = 460f;
        float cardH = 104f;
        Rect card = new Rect(sw * 0.5f - cardW * 0.5f, 176f, cardW, cardH);

        Color cardAccent = _dirCalibrator.Stage == F1Sim.Simulation.TiltDirectionCalibrationStage.HoldLevel
            ? new Color(0.35f, 0.85f, 1f)
            : (_dirCalibrator.Stage == F1Sim.Simulation.TiltDirectionCalibrationStage.TiltRightDown
                ? new Color(1f, 0.78f, 0.22f)
                : (_calibConfirmTimer > 0f ? new Color(0.25f, 1f, 0.45f) : new Color(1f, 0.48f, 0.25f)));

        Color prev = GUI.color;
        GUI.color = new Color(0.05f, 0.07f, 0.11f, 0.90f);
        GUI.DrawTexture(card, _zonePixel);

        GUI.color = cardAccent;
        GUI.DrawTexture(new Rect(card.x, card.y, card.width, 2f), _zonePixel);
        GUI.DrawTexture(new Rect(card.x, card.yMax - 2f, card.width, 2f), _zonePixel);
        GUI.DrawTexture(new Rect(card.x, card.y, 2f, card.height), _zonePixel);
        GUI.DrawTexture(new Rect(card.xMax - 2f, card.y, 2f, card.height), _zonePixel);

        var headStyle = new GUIStyle(GUI.skin.label)
        {
            alignment = TextAnchor.MiddleLeft,
            fontStyle = FontStyle.Bold,
            fontSize  = 15
        };
        headStyle.normal.textColor = Color.white;

        var subStyle = new GUIStyle(GUI.skin.label)
        {
            alignment = TextAnchor.MiddleLeft,
            fontStyle = FontStyle.Normal,
            fontSize  = 12
        };
        subStyle.normal.textColor = new Color(0.82f, 0.88f, 0.96f);

        if (_dirCalibrator.Stage == F1Sim.Simulation.TiltDirectionCalibrationStage.HoldLevel)
        {
            DrawProgressRing(card.x + 48f, card.y + card.height * 0.5f, 26f, _dirCalibrator.Step1Progress,
                new Color(0.35f, 0.9f, 1f), new Color(1f, 1f, 1f, 0.18f));
            GUI.color = Color.white;
            GUI.Label(new Rect(card.x + 92f, card.y + 18f, card.width - 104f, 28f), "Hold the phone level", headStyle);
            GUI.Label(new Rect(card.x + 92f, card.y + 48f, card.width - 104f, 24f),
                $"Step 1/2 — Capturing neutral horizon ({Mathf.RoundToInt(_dirCalibrator.Step1Progress * 100f)}%)", subStyle);
        }
        else if (_dirCalibrator.Stage == F1Sim.Simulation.TiltDirectionCalibrationStage.TiltRightDown)
        {
            // Outer ring shows tilt progress toward 15 deg; label counts down 8 s window
            DrawProgressRing(card.x + 48f, card.y + card.height * 0.5f, 28f, _dirCalibrator.Step2TiltProgress,
                new Color(0.25f, 1f, 0.45f), new Color(1f, 0.78f, 0.22f, 0.25f));
            DrawProgressRing(card.x + 48f, card.y + card.height * 0.5f, 18f, 1f - _dirCalibrator.Step2TimeoutProgress,
                new Color(1f, 0.78f, 0.22f), new Color(1f, 1f, 1f, 0.12f));

            GUI.color = Color.white;
            GUI.Label(new Rect(card.x + 92f, card.y + 16f, card.width - 104f, 28f), "Tilt the RIGHT side of the screen DOWN", headStyle);
            float rem = Mathf.Max(0f, _dirCalibrator.DirectionTimeoutSeconds - _dirCalibrator.StageElapsedSeconds);
            GUI.Label(new Rect(card.x + 92f, card.y + 46f, card.width - 104f, 24f),
                $"Step 2/2 — Tilt >= 15° ({Mathf.Abs(_dirCalibrator.CurrentDeltaDeg):0.0}° / 15° | {rem:0.0}s left)", subStyle);
        }
        else if (_calibConfirmTimer > 0f)
        {
            GUI.color = Color.white;
            headStyle.alignment = TextAnchor.MiddleCenter;
            subStyle.alignment  = TextAnchor.MiddleCenter;
            GUI.Label(new Rect(card.x + 12f, card.y + 10f, card.width - 24f, 26f),
                "Tilting right now steers right", headStyle);
            GUI.Label(new Rect(card.x + 12f, card.y + 34f, card.width - 24f, 20f),
                $"Direction calibrated (sign {(_dirCalibSign >= 0 ? "+" : "")}{_dirCalibSign}, {_dirCalibAngleDeg:+0.0;-0.0}°, Inv: {(invertTilt ? "ON" : "OFF")})", subStyle);

            // Animated steering bar moving RIGHT from center
            float anim = Mathf.Clamp01(Mathf.PingPong((3.5f - _calibConfirmTimer) * 1.15f, 1f));
            float liveRight = Mathf.Max(anim, Mathf.Clamp01(Steer));
            DrawSteerConfirmBar(new Rect(card.x + 80f, card.y + 62f, card.width - 160f, 18f), liveRight);
        }
        else if (_calibTimeoutTimer > 0f)
        {
            GUI.color = Color.white;
            headStyle.alignment = TextAnchor.MiddleCenter;
            subStyle.alignment  = TextAnchor.MiddleCenter;
            GUI.Label(new Rect(card.x + 12f, card.y + 18f, card.width - 24f, 28f),
                "No clear tilt detected after 8 s", headStyle);
            GUI.Label(new Rect(card.x + 12f, card.y + 48f, card.width - 24f, 24f),
                $"Kept previous direction setting (Invert: {(invertTilt ? "ON" : "OFF")})", subStyle);
        }

        GUI.color = prev;
    }

    void DrawProgressRing(float cx, float cy, float radius, float progress, Color activeCol, Color trackCol)
    {
        if (_zonePixel == null) return;
        const int segments = 24;
        float clamped = Mathf.Clamp01(progress);
        int litCount = Mathf.RoundToInt(clamped * segments);
        for (int i = 0; i < segments; i++)
        {
            // Start from 12 o'clock and advance clockwise
            float angle = -Mathf.PI * 0.5f + (i / (float)segments) * Mathf.PI * 2f;
            float x = cx + Mathf.Cos(angle) * radius;
            float y = cy + Mathf.Sin(angle) * radius;
            GUI.color = i < litCount ? activeCol : trackCol;
            GUI.DrawTexture(new Rect(x - 2.5f, y - 2.5f, 5f, 5f), _zonePixel);
        }
    }

    void DrawSteerConfirmBar(Rect r, float rightAmount)
    {
        if (_zonePixel == null) return;
        GUI.color = new Color(0.12f, 0.15f, 0.22f, 0.95f);
        GUI.DrawTexture(r, _zonePixel);

        float midX = r.x + r.width * 0.5f;
        float barW = Mathf.Clamp01(rightAmount) * (r.width * 0.5f - 4f);
        GUI.color = new Color(0.25f, 1f, 0.45f, 0.95f);
        GUI.DrawTexture(new Rect(midX, r.y + 3f, barW, r.height - 6f), _zonePixel);

        // Center zero tick & RIGHT label
        GUI.color = Color.white;
        GUI.DrawTexture(new Rect(midX - 1f, r.y, 2f, r.height), _zonePixel);
    }
}
