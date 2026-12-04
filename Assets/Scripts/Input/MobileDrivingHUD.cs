// MobileDrivingHUD.cs — Dedicated variable spatial pedal (Accelerator & Brake) + manual sequential gear UI & multi-touch pointer capture.
using UnityEngine;
using UnityEngine.InputSystem;
using UnityEngine.InputSystem.EnhancedTouch;
using F1Sim.Simulation;
using Touch = UnityEngine.InputSystem.EnhancedTouch.Touch;
using InputTouchPhase = UnityEngine.InputSystem.TouchPhase;

[DisallowMultipleComponent]
[RequireComponent(typeof(CarInput))]
public class MobileDrivingHUD : MonoBehaviour
{
    public const int MousePointerId = -999;
    const int MaxContacts = 32;

    readonly MobileMultiTouchCoordinator _coordinator = new MobileMultiTouchCoordinator();
    readonly MobileTouchContact[] _contactBuffer = new MobileTouchContact[MaxContacts];
    readonly MobileTouchContact[] _downQueue     = new MobileTouchContact[MaxContacts];
    int _contactCount;
    int _downQueueCount;
    int _lastProcessedFrame = -1;
    bool _enabledEnhancedTouch;

    bool _isManualGearMode = true;

    // Screen-space (bottom-left origin) zones
    public Rect BrakeZone       { get; private set; }
    public Rect ThrottleZone    { get; private set; }
    public Rect UpshiftZone     { get; private set; }
    public Rect GearReadoutZone { get; private set; }
    public Rect DownshiftZone   { get; private set; }

    public bool  IsManualGearMode   => _isManualGearMode;
    public float ThrottleValue      => _coordinator.Throttle.Value;
    public float BrakeValue         => _coordinator.Brake.Value;
    public bool  IsThrottlePressed  => _coordinator.Throttle.IsPressed;
    public bool  IsBrakePressed     => _coordinator.Brake.IsPressed;
    public bool  IsTouchSteerLeft   => _coordinator.IsSteerLeftPressed;
    public bool  IsTouchSteerRight  => _coordinator.IsSteerRightPressed;
    public float ThrottleTouchX     => _coordinator.Throttle.LastTouchX;
    public float ThrottleTouchY     => _coordinator.Throttle.LastTouchY;
    public float BrakeTouchX        => _coordinator.Brake.LastTouchX;
    public float BrakeTouchY        => _coordinator.Brake.LastTouchY;

    public MobileTouchContact[] ActiveContacts => _contactBuffer;
    public int ActiveContactCount => _contactCount;

    CarInput _input;
    CarController _ctrl;
    static Texture2D _pixel;

    void Awake()
    {
        _input = GetComponent<CarInput>();
        _ctrl  = GetComponent<CarController>();
    }

    void OnEnable()
    {
        if (!EnhancedTouchSupport.enabled)
        {
            EnhancedTouchSupport.Enable();
            _enabledEnhancedTouch = true;
        }
        Touch.onFingerDown -= HandleFingerDown;
        Touch.onFingerDown += HandleFingerDown;
    }

    void OnApplicationFocus(bool hasFocus)
    {
        if (!hasFocus) ResetAll();
    }

    void OnApplicationPause(bool paused)
    {
        if (paused) ResetAll();
    }

    void OnDisable()
    {
        Touch.onFingerDown -= HandleFingerDown;
        if (_enabledEnhancedTouch)
        {
            EnhancedTouchSupport.Disable();
            _enabledEnhancedTouch = false;
        }
        ResetAll();
    }

    void HandleFingerDown(Finger finger)
    {
        if (finger == null || _downQueueCount >= MaxContacts) return;
        var t = finger.currentTouch;
        if (!t.valid) return;

        int id = t.touchId;
        // Avoid duplicating an already-queued down event for the same pointerId within this frame
        for (int i = 0; i < _downQueueCount; i++)
        {
            if (_downQueue[i].PointerId == id) return;
        }

        _downQueue[_downQueueCount++] = new MobileTouchContact
        {
            PointerId = id,
            X         = t.screenPosition.x,
            Y         = t.screenPosition.y,
            IsBegan   = true,
            IsPressed = true,
            IsEnded   = t.ended
        };
    }

    public void ResetAll()
    {
        _coordinator.ResetAll();
        _downQueueCount = 0;
        _contactCount   = 0;
    }

    public bool ConsumeUpshiftRequest()   => _coordinator.ConsumeUpshiftRequest();
    public bool ConsumeDownshiftRequest() => _coordinator.ConsumeDownshiftRequest();

    public bool OwnsPointer(int pointerId) => _coordinator.OwnsPointer(pointerId);
    public bool OwnsDrivingHudPointer(int pointerId) => _coordinator.OwnsDrivingHudPointer(pointerId);

    public bool IsOverInteractiveControl(Vector2 screenPos)
    {
        return BrakeZone.Contains(screenPos) ||
               ThrottleZone.Contains(screenPos) ||
               UpshiftZone.Contains(screenPos) ||
               DownshiftZone.Contains(screenPos) ||
               GearReadoutZone.Contains(screenPos);
    }

    public void UpdateLayout(float screenW, float screenH)
    {
        float s = Mathf.Clamp(screenH / 720f, 0.65f, 1.8f);
        float marginX = Mathf.Max(14f * s, screenW * 0.025f);
        float marginY = Mathf.Max(12f * s, screenH * 0.03f);

        float pedalW = Mathf.Clamp(screenW * 0.145f, 100f * s, 210f * s);
        float pedalH = Mathf.Clamp(screenH * 0.44f, 190f * s, 440f * s);

        BrakeZone    = new Rect(marginX, marginY, pedalW, pedalH);
        ThrottleZone = new Rect(screenW - marginX - pedalW, marginY, pedalW, pedalH);

        // Gear shifting cluster placed ergonomically to the left of Accelerator,
        // staying well clear of the center road and bottom speedometer cluster.
        float gearGapX = 12f * s;
        float btnW = Mathf.Clamp(screenW * 0.068f, 58f * s, 98f * s);
        float clusterX = ThrottleZone.x - btnW - gearGapX;
        float vGap = 8f * s;
        float shiftH = (pedalH - 2f * vGap) * 0.34f;
        float gearH  = (pedalH - 2f * vGap) * 0.32f;

        DownshiftZone   = new Rect(clusterX, marginY, btnW, shiftH);
        GearReadoutZone = new Rect(clusterX, marginY + shiftH + vGap, btnW, gearH);
        UpshiftZone     = new Rect(clusterX, marginY + shiftH + vGap + gearH + vGap, btnW, shiftH);
    }

    /// <summary>
    /// Collects all simultaneous touch contacts via EnhancedTouch (preserving sub-frame taps and independent
    /// pointer IDs across all fingers) and routes them through MobileMultiTouchCoordinator without stealing.
    /// </summary>
    public void ProcessInputs(float screenW, float screenH, Rect pitZone, Rect drsZone, bool touchSteerEnabled = false)
    {
        UpdateLayout(screenW, screenH);

        if (_lastProcessedFrame == Time.frameCount) return;
        _lastProcessedFrame = Time.frameCount;

        _contactCount = 0;

        if (EnhancedTouchSupport.enabled)
        {
            var activeTouches = Touch.activeTouches;
            int n = activeTouches.Count;
            for (int i = 0; i < n && _contactCount < MaxContacts; i++)
            {
                var t = activeTouches[i];
                if (!t.valid) continue;

                int id = t.touchId;
                bool hadQueuedDown = ConsumeQueuedDown(id);
                bool ended = t.ended;

                _contactBuffer[_contactCount++] = new MobileTouchContact
                {
                    PointerId = id,
                    X         = t.screenPosition.x,
                    Y         = t.screenPosition.y,
                    IsBegan   = t.began || hadQueuedDown,
                    IsPressed = t.inProgress || t.began || hadQueuedDown,
                    IsEnded   = ended
                };
            }

            // Include any ultra-fast sub-frame tap caught by onFingerDown that already rotated out of activeTouches
            for (int i = 0; i < _downQueueCount && _contactCount < MaxContacts; i++)
            {
                _contactBuffer[_contactCount++] = _downQueue[i];
            }
            _downQueueCount = 0;
        }
        else if (Touchscreen.current != null)
        {
            var touches = Touchscreen.current.touches;
            for (int i = 0; i < touches.Count && _contactCount < MaxContacts; i++)
            {
                var touch = touches[i];
                var phase = touch.phase.ReadValue();
                if (phase == InputTouchPhase.None) continue;

                Vector2 pos = touch.position.ReadValue();
                _contactBuffer[_contactCount++] = new MobileTouchContact
                {
                    PointerId = touch.touchId.ReadValue(),
                    X         = pos.x,
                    Y         = pos.y,
                    IsBegan   = phase == InputTouchPhase.Began,
                    IsPressed = phase == InputTouchPhase.Began || phase == InputTouchPhase.Moved || phase == InputTouchPhase.Stationary,
                    IsEnded   = phase == InputTouchPhase.Ended || phase == InputTouchPhase.Canceled
                };
            }
        }

        // Desktop / Editor mouse testing only when no multi-touch contacts are active (never collides on mobile)
        var mouse = Mouse.current;
        if (mouse != null && _contactCount < MaxContacts)
        {
            bool hasTouchContacts = _contactCount > 0;
            bool ownsMouse = _coordinator.OwnsPointer(MousePointerId);
            if (!hasTouchContacts && (mouse.leftButton.isPressed || ownsMouse || mouse.leftButton.wasReleasedThisFrame))
            {
                Vector2 mp = mouse.position.ReadValue();
                _contactBuffer[_contactCount++] = new MobileTouchContact
                {
                    PointerId = MousePointerId,
                    X         = mp.x,
                    Y         = mp.y,
                    IsBegan   = mouse.leftButton.wasPressedThisFrame,
                    IsPressed = mouse.leftButton.isPressed,
                    IsEnded   = mouse.leftButton.wasReleasedThisFrame || !mouse.leftButton.isPressed
                };
            }
            else if (hasTouchContacts && ownsMouse)
            {
                // Keep existing mouse hold isolated if mouse was already captured
                Vector2 mp = mouse.position.ReadValue();
                _contactBuffer[_contactCount++] = new MobileTouchContact
                {
                    PointerId = MousePointerId,
                    X         = mp.x,
                    Y         = mp.y,
                    IsBegan   = false,
                    IsPressed = mouse.leftButton.isPressed,
                    IsEnded   = !mouse.leftButton.isPressed
                };
            }
        }

        float toolbarBandPx = Mathf.Min(170f, screenH * 0.35f);
        var zones = new MobileHudZones
        {
            ScreenWidth       = screenW,
            ScreenHeight      = screenH,
            BrakeZone         = ToTouchRect(BrakeZone),
            ThrottleZone      = ToTouchRect(ThrottleZone),
            UpshiftZone       = ToTouchRect(UpshiftZone),
            DownshiftZone     = ToTouchRect(DownshiftZone),
            GearReadoutZone   = ToTouchRect(GearReadoutZone),
            PitZone           = ToTouchRect(pitZone),
            DrsZone           = ToTouchRect(drsZone),
            ToolbarBlockYMin  = screenH - toolbarBandPx,
            TouchSteerEnabled = touchSteerEnabled
        };

        _coordinator.StepFrame(_contactBuffer, _contactCount, zones);

        if (_coordinator.ConsumeModeToggleRequest())
        {
            _isManualGearMode = !_isManualGearMode;
        }
    }

    bool ConsumeQueuedDown(int pointerId)
    {
        for (int i = 0; i < _downQueueCount; i++)
        {
            if (_downQueue[i].PointerId != pointerId) continue;
            for (int j = i; j < _downQueueCount - 1; j++)
                _downQueue[j] = _downQueue[j + 1];
            _downQueueCount--;
            return true;
        }
        return false;
    }

    static TouchRect ToTouchRect(Rect r) => new TouchRect(r.x, r.y, r.width, r.height);

    void OnGUI()
    {
        if (_input == null || !_input.showZones) return;
        if (Event.current.type != EventType.Repaint) return;

        EnsurePixel();
        float sh = Screen.height;
        Color prev = GUI.color;

        // 1. Variable Brake Slider (Left)
        DrawVariablePedal(
            ToGui(BrakeZone, sh),
            BrakeValue,
            IsBrakePressed,
            "BRAKE",
            new Color(1f, 0.28f, 0.28f));

        // 2. Variable Accelerator Slider (Right)
        DrawVariablePedal(
            ToGui(ThrottleZone, sh),
            ThrottleValue,
            IsThrottlePressed,
            "GAS",
            new Color(0.2f, 0.95f, 0.35f));

        // 3. Manual Gear Cluster (Right side, left of Accelerator)
        int gear = _ctrl != null ? _ctrl.Gear : 1;
        bool isShifting = _ctrl != null && _ctrl.IsShifting;
        string gearText = gear == -1 ? "R" : (gear == 0 ? "N" : gear.ToString());
        Color gearCol = gear == -1
            ? new Color(1f, 0.32f, 0.32f)
            : (gear == 0 ? new Color(0.3f, 1f, 0.45f) : new Color(0.95f, 0.97f, 1f));

        bool canUp   = !isShifting && (gear == -1 ? (_ctrl == null || _ctrl.ForwardSpeedMs >= -0.5f) : gear < 8);
        bool canDown = !isShifting && (gear > 1 || (gear >= 0 && (_ctrl == null || _ctrl.ForwardSpeedMs <= 0.5f)));

        CarInput.DrawModernButton(
            ToGui(UpshiftZone, sh),
            "+",
            canUp ? new Color(0.35f, 0.85f, 1f) : new Color(0.35f, 0.38f, 0.42f),
            _coordinator.UpshiftGate.IsPressed,
            "UP");

        CarInput.DrawModernButton(
            ToGui(GearReadoutZone, sh),
            gearText,
            gearCol,
            isShifting,
            _isManualGearMode ? "MAN" : "AUTO");

        CarInput.DrawModernButton(
            ToGui(DownshiftZone, sh),
            "−",
            canDown ? new Color(1f, 0.72f, 0.25f) : new Color(0.35f, 0.38f, 0.42f),
            _coordinator.DownshiftGate.IsPressed,
            "DN");

        GUI.color = prev;
    }

    static void DrawVariablePedal(Rect r, float intensity, bool active, string label, Color accent)
    {
        if (r.width <= 0f || r.height <= 0f) return;

        float clamped = Mathf.Clamp01(intensity);

        // Track background
        GUI.color = new Color(0.05f, 0.07f, 0.10f, active ? 0.82f : 0.62f);
        GUI.DrawTexture(r, _pixel);

        // Continuous vertical fill bar from bottom (0%) to top (100%)
        if (clamped > 0.005f)
        {
            float fillH = r.height * clamped;
            Rect fillRect = new Rect(r.x, r.yMax - fillH, r.width, fillH);
            GUI.color = new Color(accent.r, accent.g, accent.b, active ? 0.52f : 0.35f);
            GUI.DrawTexture(fillRect, _pixel);

            // Crisp thumb line at exact finger height
            GUI.color = accent;
            GUI.DrawTexture(new Rect(r.x, r.yMax - fillH - 2f, r.width, 4f), _pixel);
        }

        // subtle 25% / 50% / 75% scale ticks on inner edge
        GUI.color = new Color(1f, 1f, 1f, 0.20f);
        for (int q = 1; q <= 3; q++)
        {
            float ty = r.yMax - r.height * (q * 0.25f);
            GUI.DrawTexture(new Rect(r.x + 4f, ty, 12f, 1.5f), _pixel);
            GUI.DrawTexture(new Rect(r.xMax - 16f, ty, 12f, 1.5f), _pixel);
        }

        // Border outline
        float bw = active ? 3.0f : 2.0f;
        GUI.color = active ? accent : new Color(accent.r, accent.g, accent.b, 0.70f);
        GUI.DrawTexture(new Rect(r.x, r.y, r.width, bw), _pixel);
        GUI.DrawTexture(new Rect(r.x, r.yMax - bw, r.width, bw), _pixel);
        GUI.DrawTexture(new Rect(r.x, r.y, bw, r.height), _pixel);
        GUI.DrawTexture(new Rect(r.xMax - bw, r.y, bw, r.height), _pixel);

        // Label + live percentage readout
        GUI.color = Color.white;
        var titleStyle = new GUIStyle(GUI.skin.label)
        {
            alignment = TextAnchor.UpperCenter,
            fontStyle = FontStyle.Bold,
            fontSize  = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.09f), 11, 18)
        };
        titleStyle.normal.textColor = active ? Color.white : new Color(accent.r, accent.g, accent.b, 0.95f);
        GUI.Label(new Rect(r.x, r.y + 8f, r.width, 26f), label, titleStyle);

        var pctStyle = new GUIStyle(GUI.skin.label)
        {
            alignment = TextAnchor.LowerCenter,
            fontStyle = FontStyle.Bold,
            fontSize  = Mathf.Clamp(Mathf.RoundToInt(r.height * 0.11f), 12, 22)
        };
        pctStyle.normal.textColor = active ? Color.white : new Color(0.85f, 0.88f, 0.92f, 0.85f);
        GUI.Label(new Rect(r.x, r.yMax - 30f, r.width, 24f), $"{Mathf.RoundToInt(clamped * 100f)}%", pctStyle);
    }

    static void EnsurePixel()
    {
        if (_pixel != null) return;
        _pixel = new Texture2D(1, 1);
        _pixel.SetPixel(0, 0, Color.white);
        _pixel.Apply();
    }

    static Rect ToGui(Rect z, float screenH) => new Rect(z.x, screenH - z.yMax, z.width, z.height);
}
