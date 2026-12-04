// MobileDrivingControlsMath.cs — Pure C#, no UnityEngine.
// Spatial variable pedal mapping, pointer-capture tracking, single-shot shift button gating,
// and simultaneous multi-touch pointer ownership coordinator.
using System;

namespace F1Sim.Simulation
{
    /// <summary>
    /// Stateful pointer-captured vertical slider tracker for Accelerator and Brake pedals.
    /// Captures one pointer ID on touch-down, continues tracking even if the finger moves
    /// outside the visual zone, clamps normalized intensity to [0, 1], and resets to 0 on release/cancel.
    /// </summary>
    public sealed class SpatialPedalTracker
    {
        public const int NoPointer = -1;

        public int   ActivePointerId { get; private set; } = NoPointer;
        public bool  IsPressed       => ActivePointerId != NoPointer;
        public float Value           { get; private set; }
        public float LastTouchX      { get; private set; } = -1f;
        public float LastTouchY      { get; private set; } = -1f;

        /// <summary>
        /// Evaluates normalized vertical position inside [rectMinY, rectMinY + rectHeight] clamped to [0, 1].
        /// </summary>
        public static float ComputeNormalizedHeight(float touchY, float rectMinY, float rectHeight)
        {
            if (rectHeight <= 1e-4f) return 0f;
            return Math.Clamp((touchY - rectMinY) / rectHeight, 0f, 1f);
        }

        /// <summary>
        /// Attempts to capture a pointer on touch-down. Returns false if another pointer already owns this pedal.
        /// </summary>
        public bool TryBegin(int pointerId, float touchX, float touchY, float rectMinY, float rectHeight)
        {
            if (ActivePointerId != NoPointer && ActivePointerId != pointerId)
                return false;

            ActivePointerId = pointerId;
            LastTouchX = touchX;
            LastTouchY = touchY;
            Value = ComputeNormalizedHeight(touchY, rectMinY, rectHeight);
            return true;
        }

        /// <summary>
        /// Updates pedal intensity while the captured pointer is held (works even outside zone bounds).
        /// </summary>
        public bool TryUpdate(int pointerId, float touchX, float touchY, float rectMinY, float rectHeight)
        {
            if (ActivePointerId != pointerId)
                return false;

            LastTouchX = touchX;
            LastTouchY = touchY;
            Value = ComputeNormalizedHeight(touchY, rectMinY, rectHeight);
            return true;
        }

        /// <summary>
        /// Releases pointer ownership and returns output cleanly to 0.
        /// </summary>
        public bool TryEnd(int pointerId)
        {
            if (ActivePointerId != pointerId)
                return false;

            Reset();
            return true;
        }

        /// <summary>
        /// Resets capture and zeroes output safely (used on focus loss, pause, or reset).
        /// </summary>
        public void Reset()
        {
            ActivePointerId = NoPointer;
            Value           = 0f;
            LastTouchX      = -1f;
            LastTouchY      = -1f;
        }
    }

    /// <summary>
    /// Single-shot latched button gate for manual sequential gear shifts (+ / -).
    /// Guarantees one deliberate press triggers at most one shift request; holding never repeats.
    /// </summary>
    public sealed class ShiftButtonGate
    {
        public const int NoPointer = -1;

        public int  ActivePointerId { get; private set; } = NoPointer;
        public bool IsPressed       => ActivePointerId != NoPointer;

        /// <summary>
        /// Latches pointerId on initial press. Returns true ONLY on the fresh press transition.
        /// Holding the same pointer returns false; additional pointers cannot trigger while held.
        /// </summary>
        public bool TryPress(int pointerId)
        {
            if (ActivePointerId != NoPointer)
                return false;

            ActivePointerId = pointerId;
            return true;
        }

        /// <summary>
        /// Releases pointer latch once touch/click ends.
        /// </summary>
        public bool TryRelease(int pointerId)
        {
            if (ActivePointerId != pointerId)
                return false;

            ActivePointerId = NoPointer;
            return true;
        }

        public void Reset()
        {
            ActivePointerId = NoPointer;
        }
    }

    public readonly struct TouchRect
    {
        public readonly float MinX;
        public readonly float MinY;
        public readonly float Width;
        public readonly float Height;

        public TouchRect(float minX, float minY, float width, float height)
        {
            MinX = minX;
            MinY = minY;
            Width = width;
            Height = height;
        }

        public bool Contains(float x, float y, float pad = 0f)
        {
            if (Width <= 0f || Height <= 0f) return false;
            return x >= MinX - pad && x <= MinX + Width + pad &&
                   y >= MinY - pad && y <= MinY + Height + pad;
        }

        public bool ContainsCircle(float x, float y, float pad = 0f)
        {
            if (Width <= 0f || Height <= 0f) return false;
            float cx = MinX + Width * 0.5f;
            float cy = MinY + Height * 0.5f;
            float rad = Width * 0.5f + pad;
            float dx = x - cx;
            float dy = y - cy;
            return dx * dx + dy * dy <= rad * rad;
        }
    }

    public struct MobileTouchContact
    {
        public int   PointerId;
        public float X;
        public float Y;
        public bool  IsBegan;
        public bool  IsPressed;
        public bool  IsEnded;
    }

    public struct MobileHudZones
    {
        public float     ScreenWidth;
        public float     ScreenHeight;
        public TouchRect BrakeZone;
        public TouchRect ThrottleZone;
        public TouchRect UpshiftZone;
        public TouchRect DownshiftZone;
        public TouchRect GearReadoutZone;
        public TouchRect PitZone;
        public TouchRect DrsZone;
        public float     ToolbarBlockYMin; // Touch contacts with Y >= ToolbarBlockYMin belong to top HUD toolbar
        public bool      TouchSteerEnabled;
    }

    /// <summary>
    /// Pure-C# simultaneous multi-touch router with independent per-control pointer ID ownership.
    /// Zero allocations per frame; supports arbitrary concurrent fingers across pedals, gears, and steering.
    /// </summary>
    public sealed class MobileMultiTouchCoordinator
    {
        const int MaxTrackedPointers = 32;

        public readonly SpatialPedalTracker Throttle       = new SpatialPedalTracker();
        public readonly SpatialPedalTracker Brake          = new SpatialPedalTracker();
        public readonly ShiftButtonGate     UpshiftGate    = new ShiftButtonGate();
        public readonly ShiftButtonGate     DownshiftGate  = new ShiftButtonGate();
        public readonly ShiftButtonGate     ModeToggleGate = new ShiftButtonGate();

        public int  SteerLeftPointerId  { get; private set; } = SpatialPedalTracker.NoPointer;
        public int  SteerRightPointerId { get; private set; } = SpatialPedalTracker.NoPointer;
        public bool IsSteerLeftPressed  => SteerLeftPointerId != SpatialPedalTracker.NoPointer;
        public bool IsSteerRightPressed => SteerRightPointerId != SpatialPedalTracker.NoPointer;

        public bool PendingUpshift    { get; private set; }
        public bool PendingDownshift  { get; private set; }
        public bool PendingModeToggle { get; private set; }

        readonly int[]  _prevActiveIds = new int[MaxTrackedPointers];
        int             _prevActiveCount;
        readonly int[]  _ignoredIds    = new int[MaxTrackedPointers];
        int             _ignoredCount;
        readonly bool[] _handledFlags  = new bool[MaxTrackedPointers];

        public bool OwnsDrivingHudPointer(int pointerId)
        {
            return Throttle.ActivePointerId       == pointerId ||
                   Brake.ActivePointerId          == pointerId ||
                   UpshiftGate.ActivePointerId    == pointerId ||
                   DownshiftGate.ActivePointerId  == pointerId ||
                   ModeToggleGate.ActivePointerId == pointerId;
        }

        public bool OwnsPointer(int pointerId)
        {
            return OwnsDrivingHudPointer(pointerId) ||
                   SteerLeftPointerId  == pointerId ||
                   SteerRightPointerId == pointerId;
        }

        public bool ConsumeUpshiftRequest()
        {
            if (!PendingUpshift) return false;
            PendingUpshift = false;
            return true;
        }

        public bool ConsumeDownshiftRequest()
        {
            if (!PendingDownshift) return false;
            PendingDownshift = false;
            return true;
        }

        public bool ConsumeModeToggleRequest()
        {
            if (!PendingModeToggle) return false;
            PendingModeToggle = false;
            return true;
        }

        public void ResetAll()
        {
            Throttle.Reset();
            Brake.Reset();
            UpshiftGate.Reset();
            DownshiftGate.Reset();
            ModeToggleGate.Reset();
            SteerLeftPointerId  = SpatialPedalTracker.NoPointer;
            SteerRightPointerId = SpatialPedalTracker.NoPointer;
            PendingUpshift    = false;
            PendingDownshift  = false;
            PendingModeToggle = false;
            _prevActiveCount  = 0;
            _ignoredCount     = 0;
        }

        /// <summary>
        /// Processes a frame's active and ending touch contacts independently without pointer stealing
        /// or global single-touch locks. Fast same-frame taps (IsBegan &amp;&amp; IsEnded) both fire and release cleanly.
        /// </summary>
        public void StepFrame(MobileTouchContact[] contacts, int contactCount, in MobileHudZones zones)
        {
            int count = Math.Clamp(contactCount, 0, MaxTrackedPointers);

            // 1. Prune any owned pointer whose contact vanished cleanly (neither active nor ending this frame)
            PruneMissingPointers(contacts, count);

            // 2. Route ongoing held pointers strictly to their owning controls first
            for (int i = 0; i < count; i++)
            {
                _handledFlags[i] = false;
                ref readonly var c = ref contacts[i];
                if (!c.IsPressed && !c.IsBegan) continue;

                int id = c.PointerId;
                if (Throttle.TryUpdate(id, c.X, c.Y, zones.ThrottleZone.MinY, zones.ThrottleZone.Height))
                {
                    _handledFlags[i] = true;
                    continue;
                }
                if (Brake.TryUpdate(id, c.X, c.Y, zones.BrakeZone.MinY, zones.BrakeZone.Height))
                {
                    _handledFlags[i] = true;
                    continue;
                }
                if (UpshiftGate.ActivePointerId == id ||
                    DownshiftGate.ActivePointerId == id ||
                    ModeToggleGate.ActivePointerId == id ||
                    SteerLeftPointerId == id ||
                    SteerRightPointerId == id ||
                    ContainsId(_ignoredIds, _ignoredCount, id))
                {
                    _handledFlags[i] = true;
                }
            }

            // 3. Claim newly arrived touches independently by zone without blocking concurrent controls
            for (int i = 0; i < count; i++)
            {
                if (_handledFlags[i]) continue;
                ref readonly var c = ref contacts[i];

                // Recognize new presses both via explicit IsBegan and via pointer-ID edge detection
                bool isNewPress = c.IsBegan || (c.IsPressed && !ContainsId(_prevActiveIds, _prevActiveCount, c.PointerId));
                if (!isNewPress) continue;

                int id = c.PointerId;
                float x = c.X;
                float y = c.Y;

                // Top toolbar, Pit Limiter, and DRS buttons never start pedal/gear/steering captures
                if ((zones.ToolbarBlockYMin > 0f && y >= zones.ToolbarBlockYMin) ||
                    zones.PitZone.ContainsCircle(x, y, 4f) ||
                    zones.DrsZone.ContainsCircle(x, y, 4f))
                {
                    AddId(_ignoredIds, ref _ignoredCount, id);
                    continue;
                }

                // Discrete gear buttons (strict hit first, then 4 px touch slop cleanly inside gaps)
                if (zones.UpshiftZone.Contains(x, y) || zones.UpshiftZone.Contains(x, y, 4f))
                {
                    if (UpshiftGate.TryPress(id)) PendingUpshift = true;
                    continue;
                }
                if (zones.DownshiftZone.Contains(x, y) || zones.DownshiftZone.Contains(x, y, 4f))
                {
                    if (DownshiftGate.TryPress(id)) PendingDownshift = true;
                    continue;
                }
                if (zones.GearReadoutZone.Contains(x, y))
                {
                    if (ModeToggleGate.TryPress(id)) PendingModeToggle = true;
                    continue;
                }

                // Continuous variable pedals
                if (zones.ThrottleZone.Contains(x, y))
                {
                    Throttle.TryBegin(id, x, y, zones.ThrottleZone.MinY, zones.ThrottleZone.Height);
                    continue;
                }
                if (zones.BrakeZone.Contains(x, y))
                {
                    Brake.TryBegin(id, x, y, zones.BrakeZone.MinY, zones.BrakeZone.Height);
                    continue;
                }

                // Continuous Touch-mode steering (isolated from pedals and gear controls)
                if (zones.TouchSteerEnabled)
                {
                    if (x < zones.ScreenWidth * 0.5f)
                    {
                        if (SteerLeftPointerId == SpatialPedalTracker.NoPointer)
                            SteerLeftPointerId = id;
                    }
                    else
                    {
                        if (SteerRightPointerId == SpatialPedalTracker.NoPointer)
                            SteerRightPointerId = id;
                    }
                }
            }

            // 4. Release only pointers marked ended/canceled this frame; other controls remain held
            for (int i = 0; i < count; i++)
            {
                ref readonly var c = ref contacts[i];
                if (!c.IsEnded) continue;
                ReleasePointer(c.PointerId);
            }

            // Clear TouchSteer pointers immediately if Touch steering mode was disabled mid-hold
            if (!zones.TouchSteerEnabled)
            {
                SteerLeftPointerId  = SpatialPedalTracker.NoPointer;
                SteerRightPointerId = SpatialPedalTracker.NoPointer;
            }

            // 5. Record active non-ended pointer IDs for next frame edge detection
            _prevActiveCount = 0;
            for (int i = 0; i < count; i++)
            {
                ref readonly var c = ref contacts[i];
                if (c.IsPressed && !c.IsEnded && _prevActiveCount < MaxTrackedPointers)
                {
                    _prevActiveIds[_prevActiveCount++] = c.PointerId;
                }
            }
        }

        void PruneMissingPointers(MobileTouchContact[] contacts, int count)
        {
            if (Throttle.IsPressed && !HasPointer(contacts, count, Throttle.ActivePointerId))
                Throttle.Reset();
            if (Brake.IsPressed && !HasPointer(contacts, count, Brake.ActivePointerId))
                Brake.Reset();
            if (UpshiftGate.IsPressed && !HasPointer(contacts, count, UpshiftGate.ActivePointerId))
                UpshiftGate.Reset();
            if (DownshiftGate.IsPressed && !HasPointer(contacts, count, DownshiftGate.ActivePointerId))
                DownshiftGate.Reset();
            if (ModeToggleGate.IsPressed && !HasPointer(contacts, count, ModeToggleGate.ActivePointerId))
                ModeToggleGate.Reset();
            if (SteerLeftPointerId != SpatialPedalTracker.NoPointer && !HasPointer(contacts, count, SteerLeftPointerId))
                SteerLeftPointerId = SpatialPedalTracker.NoPointer;
            if (SteerRightPointerId != SpatialPedalTracker.NoPointer && !HasPointer(contacts, count, SteerRightPointerId))
                SteerRightPointerId = SpatialPedalTracker.NoPointer;

            for (int i = _ignoredCount - 1; i >= 0; i--)
            {
                if (!HasPointer(contacts, count, _ignoredIds[i]))
                    RemoveAt(_ignoredIds, ref _ignoredCount, i);
            }
        }

        void ReleasePointer(int id)
        {
            Throttle.TryEnd(id);
            Brake.TryEnd(id);
            UpshiftGate.TryRelease(id);
            DownshiftGate.TryRelease(id);
            ModeToggleGate.TryRelease(id);
            if (SteerLeftPointerId == id) SteerLeftPointerId = SpatialPedalTracker.NoPointer;
            if (SteerRightPointerId == id) SteerRightPointerId = SpatialPedalTracker.NoPointer;
            RemoveId(_ignoredIds, ref _ignoredCount, id);
        }

        static bool HasPointer(MobileTouchContact[] contacts, int count, int id)
        {
            for (int i = 0; i < count; i++)
            {
                if (contacts[i].PointerId == id) return true;
            }
            return false;
        }

        static bool ContainsId(int[] ids, int count, int id)
        {
            for (int i = 0; i < count; i++)
            {
                if (ids[i] == id) return true;
            }
            return false;
        }

        static void AddId(int[] ids, ref int count, int id)
        {
            if (ContainsId(ids, count, id) || count >= MaxTrackedPointers) return;
            ids[count++] = id;
        }

        static void RemoveId(int[] ids, ref int count, int id)
        {
            for (int i = 0; i < count; i++)
            {
                if (ids[i] == id)
                {
                    RemoveAt(ids, ref count, i);
                    return;
                }
            }
        }

        static void RemoveAt(int[] ids, ref int count, int index)
        {
            for (int j = index; j < count - 1; j++)
                ids[j] = ids[j + 1];
            count--;
        }
    }
}
