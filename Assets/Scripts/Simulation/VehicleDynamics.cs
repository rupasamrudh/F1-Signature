    // VehicleDynamics.cs — Pure C#, no UnityEngine. 4-wheel dynamic vehicle model.
    // Body frame: x forward, y left, yaw rate R positive = turning left.
    // Input steer: +1 = right. World: Unity-style (X right, Z forward), Yaw clockwise from +Z.
    using System;

    namespace F1Sim.Simulation
    {
        public class VehicleDynamics
        {
            public readonly CarParams P;

            // World position and orientation
            public float X, Z, Yaw;

            // Body-frame velocities and yaw rate
            public float Vx, Vy, R;

            // Filtered longitudinal acceleration (for load transfer on next frame)
            public float Ax;

            // Measured lateral acceleration this frame
            public float ayBody;
            public float fyBodyReal;

            // Steering state
            public float steerAngle;      // driver commanded after rate limit (rad, left-positive)
            public float finalSteerAngle; // after stability assist
            public float steerAngleFL;    // Ackermann steer angle on FL (rad)
            public float steerAngleFR;    // Ackermann steer angle on FR (rad)

            // Per-wheel states (0=FL,1=FR,2=RL,3=RR)
            public readonly WheelState[] Wheels = new WheelState[4]
            {
                new WheelState(), new WheelState(), new WheelState(), new WheelState()
            };

            // Powertrain and aero
            public readonly PowertrainState PT = new PowertrainState();
            public readonly AeroState       Aero = new AeroState();

            // Telemetry / HUD exposures
            public float LatG              => fyBodyReal / (P.mass * 9.81f);
            public float YawRate           => R;
            public float TotalSpeedKmh     => MathF.Sqrt(Vx * Vx + Vy * Vy) * 3.6f;
            public float SpeedKmh          => TotalSpeedKmh;
            public float VxKmh             => Vx * 3.6f;
            public float Beta              => MathF.Atan2(Vy, MathF.Max(Vx, 5f));
            public float BetaDeg           => Beta * (180f / MathF.PI);
            public float FinalSteerAngleDeg => finalSteerAngle * (180f / MathF.PI);
            public float DriverSteerAngleDeg => steerAngle * (180f / MathF.PI);
            public float SteerAngleFLDeg   => steerAngleFL * (180f / MathF.PI);
            public float SteerAngleFRDeg   => steerAngleFR * (180f / MathF.PI);
            public float DeltaAssistDeg    => DeltaAssist * (180f / MathF.PI);
            public float FrontSlipAngleAvgDeg => 0.5f * (Wheels[0].alphaLag + Wheels[1].alphaLag) * (180f / MathF.PI);
            public float RearSlipAngleAvgDeg  => 0.5f * (Wheels[2].alphaLag + Wheels[3].alphaLag) * (180f / MathF.PI);
            public float SlipAngleFLDeg    => Wheels[0].alphaLag * (180f / MathF.PI);
            public float SlipAngleFRDeg    => Wheels[1].alphaLag * (180f / MathF.PI);
            public float SlipAngleRLDeg    => Wheels[2].alphaLag * (180f / MathF.PI);
            public float SlipAngleRRDeg    => Wheels[3].alphaLag * (180f / MathF.PI);
            public float SteerFLDeg         => steerAngleFL * (180f / MathF.PI);
            public float SteerFRDeg         => steerAngleFR * (180f / MathF.PI);
            public float DeltaAssist        { get; private set; }
            public float AssistDeg          => DeltaAssist * (180f / MathF.PI);
            public float MechanicalSteerLimit { get; private set; }
            public float MechanicalSteerLimitDeg => MechanicalSteerLimit * (180f / MathF.PI);
            public float FyFrontTotal       { get; private set; }
            public float FyRearTotal        { get; private set; }
            public float RearTractionUse    { get; private set; }
            public float RearLateralGripScale { get; private set; }
            public int   Gear               => PT.Gear;
            public float EngineRpm          => PT.EngineRpm;
            public bool  IsShifting         => PT.IsShifting;
            public bool  ManualGearMode     { get => PT.ManualMode; set => PT.ManualMode = value; }

            public bool RequestUpshift()
            {
                if (PT.Gear == -1 && Vx < -0.5f) return false;
                return Powertrain.RequestUpshift(P, PT);
            }

            public bool RequestDownshift()
            {
                float omegaAvg = MathF.Max((Wheels[2].omega + Wheels[3].omega) * 0.5f, 0f);
                return Powertrain.RequestDownshift(P, PT, omegaAvg, Vx);
            }
            // Diagnostic telemetry: per-frame snap investigation
            public float FzFrontTotal       => FzFL + FzFR;
            public float FzRearTotal        => FzRL + FzRR;
            public float MuFront            => FzFrontTotal > 0f ? (FzFL * 0.5f + FzFR * 0.5f) > 0f
                                                ? MathF.Max(0.6f, P.mu0 * (1f - P.loadSens * (FzFrontTotal * 0.5f - P.fz0) / P.fz0)) : 0f
                                                : 0f;
            public float MuRear             => FzRearTotal > 0f ? MathF.Max(0.6f, P.mu0 * (1f - P.loadSens * (FzRearTotal * 0.5f - P.fz0) / P.fz0)) * P.rearTireGripMult : 0f;
            public float MaxFyFrontAvailable => MuFront * FzFrontTotal;
            public float MaxFyRearAvailable  => MuRear * FzRearTotal;

            const float AlphaPeakRad = 9.5f * MathF.PI / 180f;
            public float FrontTireSat => Math.Clamp(0.5f * (MathF.Abs(Wheels[0].alphaLag) + MathF.Abs(Wheels[1].alphaLag)) / AlphaPeakRad, 0f, 1f);
            public float RearTireSat  => Math.Clamp(0.5f * (MathF.Abs(Wheels[2].alphaLag) + MathF.Abs(Wheels[3].alphaLag)) / AlphaPeakRad, 0f, 1f);

            public float MaxTireSlip
            {
                get
                {
                    float maxA = 0f;
                    float maxK = 0f;
                    if (Wheels != null)
                    {
                        for (int i = 0; i < Wheels.Length; i++)
                        {
                            if (Wheels[i] == null) continue;
                            float a = MathF.Abs(Wheels[i].alphaLag);
                            if (a > maxA) maxA = a;
                            float k = MathF.Abs(Wheels[i].kappaLag);
                            if (k > maxK) maxK = k;
                        }
                    }
                    return MathF.Max(maxA, maxK);
                }
            }

            // Per-wheel vertical loads and tire forces (for telemetry & validation)
            public float FzFL, FzFR, FzRL, FzRR;
            public float FxFL, FxFR, FxRL, FxRR;
            public float FyFL, FyFR, FyRL, FyRR;
            public float DownforceF, DownforceR;
            public float DownforceTotal => DownforceF + DownforceR;

            // Per-wheel rotational dynamics telemetry (Phase 1B)
            public float WheelOmegaFL => Wheels[0].omega;
            public float WheelOmegaFR => Wheels[1].omega;
            public float WheelOmegaRL => Wheels[2].omega;
            public float WheelOmegaRR => Wheels[3].omega;
            public float WheelSlipFL  => Wheels[0].kappa;
            public float WheelSlipFR  => Wheels[1].kappa;
            public float WheelSlipRL  => Wheels[2].kappa;
            public float WheelSlipRR  => Wheels[3].kappa;

            // Split-mu scaling factors (1.0 default)
            public float muScaleRL = 1.0f;
            public float muScaleRR = 1.0f;

            // Track 3D physics inputs (gravity pitch component, wheel surface properties)
            public float trackPitchRad = 0f;
            public float surfaceGripFL = 1.0f;
            public float surfaceGripFR = 1.0f;
            public float surfaceGripRL = 1.0f;
            public float surfaceGripRR = 1.0f;
            public float surfaceDragFL = 1.0f;
            public float surfaceDragFR = 1.0f;
            public float surfaceDragRL = 1.0f;
            public float surfaceDragRR = 1.0f;

            // Braking performance metrics & constraint impulse accounting
            public float currentBrakingDecelG;
            public float lastBrakingPeakDecelG;
            public float initialBrakeFrontN;
            public float initialBrakeRearN;
            public float LastLongClampImpulse { get; private set; }
            public bool SpinYawDampingActive { get; private set; }
            bool isBrakingActive;
            float _reverseHoldTimer;
            bool _brakedWhileMoving;
            float tcActuated = 1.0f;
            float lastFxBody;

            // ── Phase 2B: Sprung-Mass Heave, Pitch, Roll & 4 Suspension Corners ──
            // Body frame: +X forward, +Y left, +Z up; Pitch > 0 nose-up; Roll > 0 roll right.
            public float Zcg, Vz;
            public float Pitch, PitchRate;
            public float Roll, RollRate;
            public float Az, PitchAcc, RollAcc;
            public float PitchDeg => Pitch * (180f / MathF.PI);
            public float RollDeg  => Roll  * (180f / MathF.PI);

            // Optional external vertical force / pitch moment / roll moment (zero by default)
            public float extFz, extPitchMoment, extRollMoment;

            // Phase 2C: Pure-C# 3D ground-height sampling (null = flat/manual array fallback)
            public IGroundHeightProvider GroundHeightProvider;
            readonly float[] _groundHeights     = new float[4];
            readonly float[] _prevGroundHeights = new float[4];
            readonly float[] _groundVelocities  = new float[4];
            bool _hasGroundHistory;

            public float GroundHeightFL => _groundHeights[0];
            public float GroundHeightFR => _groundHeights[1];
            public float GroundHeightRL => _groundHeights[2];
            public float GroundHeightRR => _groundHeights[3];

            public void SetWheelGroundHeights(float fl, float fr, float rl, float rr)
            {
                _groundHeights[0] = fl;
                _groundHeights[1] = fr;
                _groundHeights[2] = rl;
                _groundHeights[3] = rr;
            }

            public readonly SuspensionCorner[] Suspension = new SuspensionCorner[4]
            {
                new SuspensionCorner(), new SuspensionCorner(), new SuspensionCorner(), new SuspensionCorner()
            };

            public VehicleDynamics(CarParams p)
            {
                P = p;
                for (int i = 0; i < 4; i++)
                {
                    Wheels[i].inertia = P.wheelInertia;
                    Wheels[i].radius  = P.tireRadius;
                }
                ConfigureSuspension();
            }

            void ConfigureSuspension()
            {
                const float g = 9.81f;
                float L = MathF.Max(P.wheelbase, 0.1f);
                float a = L * (1f - P.frontWeightFrac);
                float b = L * P.frontWeightFrac;
                float f0Front = 0.5f * P.mass * g * b / L;
                float f0Rear  = 0.5f * P.mass * g * a / L;
                Suspension[0].Configure(P.springRateFront, P.damperBumpFront, P.damperReboundFront, P.suspMaxCompression, P.suspMaxDroop, P.suspBumpStopStart, P.suspBumpStopStiff, f0Front);
                Suspension[1].Configure(P.springRateFront, P.damperBumpFront, P.damperReboundFront, P.suspMaxCompression, P.suspMaxDroop, P.suspBumpStopStart, P.suspBumpStopStiff, f0Front);
                Suspension[2].Configure(P.springRateRear,  P.damperBumpRear,  P.damperReboundRear,  P.suspMaxCompression, P.suspMaxDroop, P.suspBumpStopStart, P.suspBumpStopStiff, f0Rear);
                Suspension[3].Configure(P.springRateRear,  P.damperBumpRear,  P.damperReboundRear,  P.suspMaxCompression, P.suspMaxDroop, P.suspBumpStopStart, P.suspBumpStopStiff, f0Rear);
            }

            /// <summary>
            /// Soft deadband helper: smoothly fades from 0 at |x|=0 to (|x|-db) beyond the deadband.
            /// C1-continuous – no abrupt sign flips or discontinuous jumps at the deadband boundary.
            /// </summary>
            static float SoftDeadband(float x, float db)
            {
                float absX = MathF.Abs(x);
                if (absX <= db) return 0f;
                // Smooth fade-in: starts at 0 at absX=db, rises linearly for absX>db
                return MathF.Sign(x) * (absX - db);
            }

            public void Reset(float x = 0f, float z = 0f, float yaw = 0f)
            {
                X = x; Z = z; Yaw = yaw;
                Vx = 0f; Vy = 0f; R = 0f; Ax = 0f; ayBody = 0f; fyBodyReal = 0f; lastFxBody = 0f;
                Zcg = 0f; Vz = 0f; Pitch = 0f; PitchRate = 0f; Roll = 0f; RollRate = 0f;
                Az = 0f; PitchAcc = 0f; RollAcc = 0f;
                extFz = 0f; extPitchMoment = 0f; extRollMoment = 0f;
                steerAngle = 0f; finalSteerAngle = 0f; steerAngleFL = 0f; steerAngleFR = 0f; DeltaAssist = 0f;
                MechanicalSteerLimit = P.maxSteerAngle;
                FyFrontTotal = 0f; FyRearTotal = 0f;
                RearTractionUse = 0f; RearLateralGripScale = 1f;
                FzFL = FzFR = FzRL = FzRR = 0f;
                FxFL = FxFR = FxRL = FxRR = 0f;
                FyFL = FyFR = FyRL = FyRR = 0f;
                DownforceF = DownforceR = 0f;
                muScaleRL = 1.0f; muScaleRR = 1.0f;
                currentBrakingDecelG = 0f;
                lastBrakingPeakDecelG = 0f;
                initialBrakeFrontN = 0f;
                initialBrakeRearN = 0f;
                LastLongClampImpulse = 0f;
                isBrakingActive = false;
                _reverseHoldTimer = 0f;
                _brakedWhileMoving = false;
                tcActuated = 1.0f;
                foreach (var w in Wheels)
                {
                    w.Reset();
                    w.inertia = P.wheelInertia;
                    w.radius  = P.tireRadius;
                }
                for (int i = 0; i < 4; i++)
                {
                    _groundHeights[i]     = 0f;
                    _prevGroundHeights[i] = 0f;
                    _groundVelocities[i]  = 0f;
                }
                _hasGroundHistory = false;
                ConfigureSuspension();
                PT.Reset();
                Aero.Reset();
            }

            void UpdateGroundHeights(float dt, float a, float b, float twF, float twR)
            {
                if (GroundHeightProvider != null)
                {
                    float sinY = MathF.Sin(Yaw);
                    float cosY = MathF.Cos(Yaw);
                    // Body (+X forward, +Y left) -> World (+X right, +Z forward):
                    // fwd = (sinY, cosY), left = (-cosY, sinY)
                    _groundHeights[0] = GroundHeightProvider.SampleGroundHeight(0, X + a * sinY - twF * cosY, Z + a * cosY + twF * sinY);
                    _groundHeights[1] = GroundHeightProvider.SampleGroundHeight(1, X + a * sinY + twF * cosY, Z + a * cosY - twF * sinY);
                    _groundHeights[2] = GroundHeightProvider.SampleGroundHeight(2, X - b * sinY - twR * cosY, Z - b * cosY + twR * sinY);
                    _groundHeights[3] = GroundHeightProvider.SampleGroundHeight(3, X - b * sinY + twR * cosY, Z - b * cosY - twR * sinY);
                }

                if (!_hasGroundHistory)
                {
                    for (int i = 0; i < 4; i++)
                    {
                        _prevGroundHeights[i] = _groundHeights[i];
                        _groundVelocities[i]  = 0f;
                    }
                    _hasGroundHistory = true;
                    return;
                }

                if (dt > 1e-7f)
                {
                    float alphaG = 1f - MathF.Exp(-60f * dt);
                    for (int i = 0; i < 4; i++)
                    {
                        float vRaw = (_groundHeights[i] - _prevGroundHeights[i]) / dt;
                        _groundVelocities[i] += (vRaw - _groundVelocities[i]) * alphaG;
                    }
                }
            }

            void StepSuspension(float dt, float fzFAero, float fzRAero, float cosPitch, float a, float b, float twF, float twR)
            {
                const float g = 9.81f;
                UpdateGroundHeights(dt, a, b, twF, twR);

                int nSub = Math.Max(1, (int)MathF.Ceiling(dt * 720f));
                float h = dt / nSub;

                float invM   = 1f / MathF.Max(P.mass, 1f);
                float invIyy = 1f / MathF.Max(P.pitchInertia, 10f);
                float invIxx = 1f / MathF.Max(P.rollInertia, 10f);

                // Generalized external forces on sprung CG:
                // Gravity normal (-M*g*cos(pitch)), aero downforce (-fF at +a, -fR at -b),
                // and inertial horizontal acceleration coupling (+M*ax*h_cg pitch, +M*ay*h_cg roll).
                float fzExt = -P.mass * g * cosPitch - (fzFAero + fzRAero) + extFz;
                float myExt = -a * fzFAero + b * fzRAero + lastFxBody * P.cgHeight + extPitchMoment;
                float mxExt = fyBodyReal * P.cgHeight + extRollMoment;

                void EvalAcc(float interpAlpha, out float azOut, out float pitchAccOut, out float rollAccOut)
                {
                    float g0 = _prevGroundHeights[0] + (_groundHeights[0] - _prevGroundHeights[0]) * interpAlpha;
                    float g1 = _prevGroundHeights[1] + (_groundHeights[1] - _prevGroundHeights[1]) * interpAlpha;
                    float g2 = _prevGroundHeights[2] + (_groundHeights[2] - _prevGroundHeights[2]) * interpAlpha;
                    float g3 = _prevGroundHeights[3] + (_groundHeights[3] - _prevGroundHeights[3]) * interpAlpha;

                    Suspension[0].Evaluate(Zcg + a * Pitch + twF * Roll, Vz + a * PitchRate + twF * RollRate, g0, _groundVelocities[0]);
                    Suspension[1].Evaluate(Zcg + a * Pitch - twF * Roll, Vz + a * PitchRate - twF * RollRate, g1, _groundVelocities[1]);
                    Suspension[2].Evaluate(Zcg - b * Pitch + twR * Roll, Vz - b * PitchRate + twR * RollRate, g2, _groundVelocities[2]);
                    Suspension[3].Evaluate(Zcg - b * Pitch - twR * Roll, Vz - b * PitchRate - twR * RollRate, g3, _groundVelocities[3]);

                    AntiRollBar.ApplyAxle(Suspension[0], Suspension[1], P.arbStiffnessFront);
                    AntiRollBar.ApplyAxle(Suspension[2], Suspension[3], P.arbStiffnessRear);

                    float c0 = Suspension[0].TotalForce;
                    float c1 = Suspension[1].TotalForce;
                    float c2 = Suspension[2].TotalForce;
                    float c3 = Suspension[3].TotalForce;

                    azOut       = (c0 + c1 + c2 + c3 + fzExt) * invM;
                    pitchAccOut = (a * (c0 + c1) - b * (c2 + c3) + myExt) * invIyy;
                    rollAccOut  = (twF * (c0 - c1) + twR * (c2 - c3) + mxExt) * invIxx;
                }

                // Second-order symplectic Velocity-Verlet substepping (exact O(h^2) conservative
                // shadow Hamiltonian for undamped modes and time-centered damper integration).
                EvalAcc(0f, out float az, out float pAcc, out float rAcc);
                float halfH = 0.5f * h;

                for (int sub = 0; sub < nSub; sub++)
                {
                    Vz        += az   * halfH;
                    PitchRate += pAcc * halfH;
                    RollRate  += rAcc * halfH;

                    Zcg   += Vz        * h;
                    Pitch += PitchRate * h;
                    Roll  += RollRate  * h;

                    EvalAcc((sub + 1f) / nSub, out az, out pAcc, out rAcc);

                    Vz        += az   * halfH;
                    PitchRate += pAcc * halfH;
                    RollRate  += rAcc * halfH;
                }

                // Finalize corner damper & ARB forces synchronized with final velocities and current ground heights
                EvalAcc(1f, out Az, out PitchAcc, out RollAcc);

                for (int i = 0; i < 4; i++)
                    _prevGroundHeights[i] = _groundHeights[i];
            }

            public void Step(float dt, float steer, float throttle, float brake)
            {
                const float g    = 9.81f;
                float L  = P.wheelbase;
                float a  = L * (1f - P.frontWeightFrac);  // CG to front axle
                float b  = L * P.frontWeightFrac;          // CG to rear axle
                float twF = P.trackWidthF * 0.5f;
                float twR = P.trackWidthR * 0.5f;

                float rawSpeed = MathF.Sqrt(Vx * Vx + Vy * Vy);
                float speed = MathF.Max(rawSpeed, 0.5f);

                // Auto-close DRS on heavy braking (authentic F1 regulation & safety behavior)
                if (brake > 0.25f && Aero.CurrentMode == AeroMode.Straight)
                {
                    Aero.CurrentMode = AeroMode.Corner;
                }

                // ── Aero ──────────────────────────────────────────────────────────
                var (fzFAero, fzRAero, drag) = AeroModel.Step(P, Aero, Vx, dt);

                // ── DRS Cornering Aerodynamic Instability ────────────────────────
                // When DRS is open in a straight line: low drag (~0.58 CdA) produces high top speed.
                // However, the rear wing flap is open/inverted, stripping away 93% of rear downforce.
                //
                // Authentic behavior on small vs large turns:
                // - Gentle high-speed kinks (e.g. Interlagos run up the hill from T12/13 through Curva do Café / pit straight,
                //   or Blanchimont): steering inputs (|steer| <= 0.20) and minor yaw angles are stable flat-out with DRS open.
                // - Real corners & larger turns (|steer| > 0.20, or rear stepping out |beta| > 4.6°):
                //   1. Crossflow completely detaches diffuser flow (diffuser stall), dropping remaining rear downforce to 0.
                //   2. Center of Pressure (CoP) shifts far ahead of CG, creating an uncontrollable diverging yaw moment.
                //   3. Rear tyre lateral grip collapses and stability assist is suppressed.
                //   The car cannot hold the line, snaps into massive oversteer, and slides away out of control!
                float steerMag = MathF.Abs(steer);
                float betaMag  = MathF.Abs(Beta);
                float speedRatio = Math.Clamp((speed - 14f) / 18f, 0f, 1f); // Kicks in above ~50 km/h, full effect by ~115 km/h
                float steerTurnSeverity = Math.Clamp((steerMag - 0.20f) / 0.15f, 0f, 1f);
                float slideSeverity     = Math.Clamp((betaMag - 0.08f) / 0.08f, 0f, 1f);
                float drsTurnSeverity   = MathF.Max(steerTurnSeverity, slideSeverity) * Aero.BlendFactor * speedRatio;

                if (drsTurnSeverity > 0f)
                {
                    // Total collapse of rear aero downforce
                    fzRAero = MathF.Max(0f, fzRAero * (1f - drsTurnSeverity * 1.0f));
                }

                DownforceF = fzFAero;
                DownforceR = fzRAero;

                // ── Phase 2B: Dynamic Sprung-Mass Suspension & Normal Load Solve ──
                // Replaces the Phase 1 rigid-chassis algebraic load transfer calculation.
                // Gravity and aero act solely on chassis heave/pitch; wheel normal loads
                // equal nonnegative upward corner transmission forces Fz[i] = max(0, Fsusp[i]).
                float cosPitch = MathF.Cos(trackPitchRad);
                StepSuspension(dt, fzFAero, fzRAero, cosPitch, a, b, twF, twR);

                FzFL = Suspension[0].TotalForce;
                FzFR = Suspension[1].TotalForce;
                FzRL = Suspension[2].TotalForce;
                FzRR = Suspension[3].TotalForce;

                // ── Friction coefficients per wheel (405mm wide rear tires receive mechanical grip advantage) ───
                float muFL = TireModel.Mu(P, FzFL) * surfaceGripFL;
                float muFR = TireModel.Mu(P, FzFR) * surfaceGripFR;
                float muRLBase = TireModel.Mu(P, FzRL) * muScaleRL * surfaceGripRL;
                float muRRBase = TireModel.Mu(P, FzRR) * muScaleRR * surfaceGripRR;
                float muRL = muRLBase * P.rearTireGripMult;
                float muRR = muRRBase * P.rearTireGripMult;

                if (drsTurnSeverity > 0f)
                {
                    // Diffuser stall and aerodynamic separation reduce rear tyre grip
                    float gripLoss = 1f - drsTurnSeverity * 0.45f;
                    muRL *= gripLoss;
                    muRR *= gripLoss;
                }

                // ── Grip-limited steering lock ─────────────────────────────────────
                float fzFAxleC = FzFL + FzFR;
                float fzRAxleC = FzRL + FzRR;
                float muFavg   = TireModel.Mu(P, fzFAxleC * 0.5f);
                float muRavg   = TireModel.Mu(P, fzRAxleC * 0.5f);
                float ayMax    = 0.85f * (muFavg * fzFAxleC + muRavg * fzRAxleC) / P.mass;

                // ── Speed-dependent mechanical steering response ───────────────────
                // Separates mechanical rack response from tyre grip.
                // Grip limits are handled physically by the tyre model via slip angles.
                float beta = MathF.Atan2(Vy, MathF.Max(Vx, 5f));

                float uSpeed = MathF.Max(0f, speed) / P.speedSteerRefSpeed;
                float speedScale = Math.Clamp(1.0f / (1.0f + uSpeed * uSpeed * 0.70f), P.minSteerScale, 1.0f);
                float mechanicalSteerLimit = P.maxSteerAngle * speedScale * P.steerLimitScale;
                MechanicalSteerLimit = mechanicalSteerLimit;

                // Optional fine driver modulation (defaults to 0 for pure physical rack)
                float longG = Ax / 9.81f;
                float turnMod = 1.0f;
                if (P.decelTurnGain > 0.001f && brake > 0.01f)
                {
                    float decelIntensity = Math.Clamp(-longG / 2.5f, 0f, 1f);
                    float decelAmount = MathF.Max(decelIntensity, Math.Clamp(brake, 0f, 1f));
                    turnMod = 1.0f + P.decelTurnGain * decelAmount;
                }
                else if (P.accelTurnReduction > 0.001f && throttle > 0.01f && longG > 0f)
                {
                    float accelIntensity = Math.Clamp(longG / 1.2f, 0f, 1f) * Math.Clamp(throttle, 0f, 1f);
                    turnMod = 1.0f - P.accelTurnReduction * accelIntensity;
                }

                float deltaCmd = -steer * (mechanicalSteerLimit * turnMod); // +1 steer = right → negative left-positive delta

                // ── Steering rate limit ───────────────────────────────────────────
                float u         = Math.Clamp(speed / P.steerRateSpeed, 0f, 1f);
                float steerRate = P.steerRateMax + (P.steerRateMin - P.steerRateMax) * u;
                float maxStep   = steerRate * dt;
                float diff      = deltaCmd - steerAngle;
                if (MathF.Abs(diff) <= maxStep)
                    steerAngle = deltaCmd;
                else
                    steerAngle += MathF.Sign(diff) * maxStep;

                // ── Ackermann steering angles ─────────────────────────────────────
                // Simple Ackermann: for a given centre steer angle δ,
                // inner wheel steers more, outer less. Fraction 0=parallel, 1=full Ackermann.
                float deltaFL, deltaFR;
                {
                    float R_turn = MathF.Abs(steerAngle) > 0.001f
                        ? L / MathF.Tan(MathF.Abs(steerAngle))
                        : 1e6f;
                    float innerExtra = MathF.Atan(L / (R_turn - twF)) - MathF.Abs(steerAngle);
                    float outerLess  = MathF.Abs(steerAngle) - MathF.Atan(L / (R_turn + twF));
                    float ackDelta   = P.ackermannFrac * 0.5f * (innerExtra + outerLess);

                    if (steerAngle >= 0f)                 // turning left
                    {
                        deltaFL = steerAngle + ackDelta;  // inner (left) steers more
                        deltaFR = steerAngle - ackDelta;  // outer (right) steers less
                    }
                    else                                  // turning right
                    {
                        deltaFL = steerAngle + ackDelta;  // outer (left) steers less (ackDelta ≤0 since steerAngle<0)
                        deltaFR = steerAngle - ackDelta;  // inner (right) steers more
                    }
                }

                // ── Stability assist (Smooth Counter-Steer) ────────────────────────
                if (P.enableStabilityAssist && P.stabilityAssist > 0.001f)
                {
                    float rRef = Vx * MathF.Tan(finalSteerAngle) / L; // use finalSteerAngle (post-rate-limit) for consistent rRef
                    float assistFade = Math.Clamp(speed / 3f, 0f, 1f);

                    // Smooth soft deadband: fade in linearly over 0→0.04 rad so there is NO discontinuous jump at the threshold.
                    // betaEff and yawEff now have C1-continuous transitions (no sign-flip snaps at the deadband boundary).
                    const float betaDB = 0.025f; // ~1.4 deg soft deadband
                    const float yawDB  = 0.04f;  // ~2.3 deg/s soft deadband
                    float betaSoft = SoftDeadband(beta, betaDB);
                    float yawSoft  = SoftDeadband(R - rRef, yawDB);

                    float daTarget = P.stabilityAssist * (P.kBeta * betaSoft - P.kYaw * yawSoft) * assistFade;
                    daTarget = Math.Clamp(daTarget, -P.maxAssistAngle, P.maxAssistAngle);

                    // When turning with DRS open, aerodynamic stall disables stability assist
                    if (drsTurnSeverity > 0f)
                    {
                        daTarget *= (1f - drsTurnSeverity);
                    }

                    // Smooth exponential filter eliminates sharp snaps and tank-slapper oscillations
                    DeltaAssist += (daTarget - DeltaAssist) * (1f - MathF.Exp(-P.assistFilterRate * dt));
                }
                else
                {
                    DeltaAssist = 0f;
                }

                // Apply assist to both front wheels equally and clamp within physical rack limits
                deltaFL = Math.Clamp(deltaFL + DeltaAssist, -mechanicalSteerLimit, mechanicalSteerLimit);
                deltaFR = Math.Clamp(deltaFR + DeltaAssist, -mechanicalSteerLimit, mechanicalSteerLimit);
                steerAngleFL = deltaFL;
                steerAngleFR = deltaFR;
                finalSteerAngle = (deltaFL + deltaFR) * 0.5f;

                // ── Brake-while-cornering coupling ────────────────────────────────
                // Use steer fraction only (measured lateral G is one frame behind and introduces noise).
                // steerFraction is C0-continuous: smooth monotone ramp from 0 to 1 as steer input increases.
                float steerFraction = MathF.Abs(steerAngle) / MathF.Max(P.maxSteerAngle, 0.01f);
                float cornerFactor  = 1f - P.brakeCornerCut * Math.Clamp(steerFraction, 0f, 1f);

                // ── Powertrain, Reverse Engagement & Service Braking ──────────────
                // Service brakes always act cleanly independent of gear direction.
                // In Reverse gear (Gear == -1, 2-pedal mobile mapping):
                //   - brake pedal drives backward when stationary/reversing (Vx <= 0.20 m/s)
                //   - throttle pedal commands 4-wheel service brakes while reversing (Vx < -0.10 m/s or rear spinning backward),
                //     and shifts back to 1st gear once stopped or moving forward.
                //   - if moving forward meaningfully (Vx > 0.20 m/s) while in Reverse, brake pedal applies service brakes.
                float avgRearOmega = (Wheels[2].omega + Wheels[3].omega) * 0.5f;
                float forwardThrottle = throttle;
                float reverseDemand = 0f;
                float effectiveBrake = brake;

                if (PT.Gear == -1)
                {
                    if (PT.ManualMode && PT.ManualReverseEngaged)
                    {
                        // Manual Reverse gear: Accelerator drives backward, Brake applies 4-wheel service brakes.
                        forwardThrottle = 0f;
                        effectiveBrake  = brake;
                        reverseDemand   = brake > 0.05f ? 0f : throttle;
                    }
                    else
                    {
                        bool movingBackward = Vx < -0.005f || avgRearOmega < -0.05f;
                        bool holdReverseBrake = movingBackward || isBrakingActive;
                        if (holdReverseBrake && throttle > 0.05f)
                        {
                            effectiveBrake = MathF.Max(throttle, brake);
                            forwardThrottle = 0f;
                        }
                        else if (Vx > 0.20f && brake > 0.05f)
                        {
                            effectiveBrake = brake;
                        }
                        else if (brake > 0.1f && throttle < 0.05f)
                        {
                            reverseDemand = brake;
                            effectiveBrake = 0f;
                        }
                        else if (throttle > 0.05f && !holdReverseBrake)
                        {
                            PT.Gear = 1; // Stationary and released from reverse braking: engage 1st gear for forward launch
                            PT.ManualReverseEngaged = false;
                            effectiveBrake = 0f;
                        }
                        else
                        {
                            effectiveBrake = 0f;
                        }
                    }
                }
                else
                {
                    effectiveBrake = brake;
                    if (brake <= 0.05f)
                    {
                        _brakedWhileMoving = false;
                        _reverseHoldTimer = 0f;
                    }
                    else if (rawSpeed >= 0.15f)
                    {
                        _brakedWhileMoving = true;
                        _reverseHoldTimer = 0f;
                    }
                    else if (brake > 0.1f && throttle < 0.05f && P.enableAutoReverse && rawSpeed < 0.10f && PT.Gear <= 1)
                    {
                        _reverseHoldTimer += dt;
                        float requiredHold = _brakedWhileMoving ? 0.75f : 0.04f;
                        if (_reverseHoldTimer >= requiredHold)
                        {
                            PT.Gear = -1; // Engage Reverse cleanly: immediate (40ms) from rest, 0.75s after braking to a stop
                            PT.ManualReverseEngaged = false;
                            reverseDemand = brake;
                            effectiveBrake = 0f;
                        }
                    }
                    else
                    {
                        _reverseHoldTimer = 0f;
                    }
                }

                // ── Brakes (telemetry estimate) ───────────────────────────────────
                var (bFL, bFR, bRL, bRR) = BrakeModel.Compute(
                    P, effectiveBrake, cornerFactor,
                    FzFL, FzFR, FzRL, FzRR,
                    muFL, muFR, muRLBase, muRRBase);

                if (effectiveBrake > 0.05f)
                {
                    if (!isBrakingActive)
                    {
                        isBrakingActive = true;
                        initialBrakeFrontN = bFL + bFR;
                        initialBrakeRearN  = bRL + bRR;
                        currentBrakingDecelG = 0f;
                    }
                }
                else
                {
                    if (isBrakingActive)
                    {
                        isBrakingActive = false;
                        lastBrakingPeakDecelG = currentBrakingDecelG;
                    }
                }

                float powertrainThrottle = (PT.Gear == -1 && PT.ManualMode && PT.ManualReverseEngaged) ? reverseDemand : forwardThrottle;
                var (rawWheelTorque, _, _) = Powertrain.Step(P, PT, powertrainThrottle, Vx, dt, FzRL, FzRR, Wheels[2].omega, Wheels[3].omega);
                if (PT.Gear == -1)
                {
                    // In reverse: deliver backwards drive torque capped to reverse top speed (~40 km/h) only when not braking
                    float revCap = Vx < -11f ? 0f : 1f;
                    rawWheelTorque = (effectiveBrake > 0f || reverseDemand <= 0f) ? 0f : -reverseDemand * 4500f * revCap;
                }

                float vxFL = Vx - R * twF; float vyFL = Vy + R * a;
                float vxFR = Vx + R * twF; float vyFR = Vy + R * a;
                float vxRL = Vx - R * twR; float vyRL = Vy - R * b;
                float vxRR = Vx + R * twR; float vyRR = Vy - R * b;

                float rTire = P.tireRadius;
                float invIw = 1.0f / MathF.Max(P.wheelInertia, 0.01f);

                // Assign wheel parameters and normal loads
                Wheels[0].inertia = P.wheelInertia; Wheels[0].radius = rTire; Wheels[0].fz = FzFL;
                Wheels[1].inertia = P.wheelInertia; Wheels[1].radius = rTire; Wheels[1].fz = FzFR;
                Wheels[2].inertia = P.wheelInertia; Wheels[2].radius = rTire; Wheels[2].fz = FzRL;
                Wheels[3].inertia = P.wheelInertia; Wheels[3].radius = rTire; Wheels[3].fz = FzRR;

                // Local chassis velocities along wheel rolling planes
                float cdFL = MathF.Cos(deltaFL), sdFL = MathF.Sin(deltaFL);
                float cdFR = MathF.Cos(deltaFR), sdFR = MathF.Sin(deltaFR);

                float vWheelFL = vxFL * cdFL + vyFL * sdFL;
                float vWheelFR = vxFR * cdFR + vyFR * sdFR;
                float vWheelRL = vxRL;
                float vWheelRR = vxRR;

                // Instantaneous longitudinal slip ratio from current wheel rotational states
                float slipFL = TireModel.CalcSlipRatio(Wheels[0].omega, vWheelFL, rTire);
                float slipFR = TireModel.CalcSlipRatio(Wheels[1].omega, vWheelFR, rTire);
                float slipRL = TireModel.CalcSlipRatio(Wheels[2].omega, vWheelRL, rTire);
                float slipRR = TireModel.CalcSlipRatio(Wheels[3].omega, vWheelRR, rTire);

                Wheels[0].kappa = slipFL;
                Wheels[1].kappa = slipFR;
                Wheels[2].kappa = slipRL;
                Wheels[3].kappa = slipRR;

                // Traction control based on physical rear slip ratios
                float maxRearSlip = MathF.Max(slipRL, slipRR);
                float tcFactor = 1.0f;
                float tcStartThreshold = P.tcSlipTarget * 0.70f;
                if (maxRearSlip > tcStartThreshold)
                {
                    float excess = (maxRearSlip - tcStartThreshold) / MathF.Max(P.tcSlipRange, 0.01f);
                    tcFactor = 1.0f / (1.0f + excess * excess);
                }

                // Sideslip & oversteer protection for Traction Control with smooth ECU actuation filter
                // to eliminate 60 Hz discrete torque-cut relay oscillation during split-mu / low-speed launches
                float betaDegCurrent = MathF.Abs(beta * (180f / MathF.PI));
                if (betaDegCurrent > 3.0f)
                {
                    float betaExcess = (betaDegCurrent - 3.0f) / 4.0f; // 0 at 3 deg, 1 at 7 deg
                    float oversteerTcCut = 1.0f / (1.0f + betaExcess * betaExcess * 2.5f);
                    tcFactor *= oversteerTcCut;
                }
                float tcRate = tcFactor < tcActuated ? 25f : 6f;
                tcActuated += (tcFactor - tcActuated) * (1f - MathF.Exp(-tcRate * dt));
                float tcApplied = (tcFactor >= 0.9999f && tcActuated >= 0.9999f) ? 1.0f : tcActuated;

                // Corner exit protection: scale drive torque by current rear lateral grip scale when steering or lateral G is non-zero
                float cornerExitScale = 1.0f;
                if (MathF.Abs(steer) > 0.01f || MathF.Abs(ayBody) > 0.5f)
                {
                    cornerExitScale = Math.Clamp(RearLateralGripScale, 0.75f, 1.0f);
                }

                float effectiveTorque = rawWheelTorque * cornerExitScale;

                float fxMaxRL = muRL * FzRL;
                float fxMaxRR = muRR * FzRR;
                if (P.tcForceLimitFallback)
                {
                    float maxRearForce = P.tractionFrac * (fxMaxRL + fxMaxRR);
                    effectiveTorque = MathF.Min(effectiveTorque, maxRearForce * rTire);
                }

                // Enforce rearLateralReserve: cap rear combined usage so lateral grip scale never drops below rearLateralReserve.
                // Under friction ellipse: scale = sqrt(1 - (fx/fxMax)^2) >= reserve => fx <= fxMax * sqrt(1 - reserve^2).
                float maxRearLongFrac = MathF.Sqrt(MathF.Max(0f, 1f - P.rearLateralReserve * P.rearLateralReserve));
                float maxAllowableRearForce = maxRearLongFrac * (fxMaxRL + fxMaxRR);
                if (P.rearLateralReserve > 0f)
                {
                    effectiveTorque = MathF.Min(effectiveTorque, maxAllowableRearForce * rTire);
                }

                // Apply smoothed ECU traction-control modulation proportionally to grip-bounded drive torque
                if (effectiveTorque > 0f)
                {
                    effectiveTorque *= tcApplied;
                }

                // Limited slip differential (diffLockFrac)
                // Slower wheel gets extra drive torque in proportion to speed difference in rotation direction, capped by diffLockFrac
                float deltaOmega = Wheels[2].omega - Wheels[3].omega;
                float avgOmega   = (Wheels[2].omega + Wheels[3].omega) * 0.5f;
                float direction  = MathF.Sign(avgOmega);
                if (MathF.Abs(direction) < 0.001f) direction = 1f;

                float normDiff   = Math.Clamp((deltaOmega * direction) / MathF.Max(MathF.Abs(avgOmega), 1f), -1f, 1f);
                float transferFrac = Math.Clamp(normDiff * 1.5f, -P.diffLockFrac, P.diffLockFrac);

                float torqueRL = effectiveTorque * (0.5f - 0.5f * transferFrac);
                float torqueRR = effectiveTorque * (0.5f + 0.5f * transferFrac);

                // Compute physical Brake Torques for each wheel (with wheel velocities for reverse ABS symmetry)
                float[] slips   = { slipFL, slipFR, slipRL, slipRR };
                float[] loads   = { FzFL, FzFR, FzRL, FzRR };
                float[] mus     = { muFL, muFR, muRL, muRR };
                float[] vWheels = { vWheelFL, vWheelFR, vWheelRL, vWheelRR };
                var (tbFL, tbFR, tbRL, tbRR) = BrakeModel.ComputeBrakeTorques(
                    P, effectiveBrake, cornerFactor, rTire, slips, loads, mus, vWheels);

                float[] tDrives = { 0f, 0f, torqueRL, torqueRR };
                float[] tBrakes = { tbFL, tbFR, tbRL, tbRR };

                // ── Slip angles and raw lateral force demands per wheel ───────────
                // Corner positions (body frame, x forward, y left):
                // FL: (a, +twF), FR: (a, -twF), RL: (-b, +twR), RR: (-b, -twR)
                float spFL = MathF.Max(MathF.Sqrt(vxFL*vxFL + vyFL*vyFL), 0.5f);
                float spFR = MathF.Max(MathF.Sqrt(vxFR*vxFR + vyFR*vyFR), 0.5f);
                float spRL = MathF.Max(MathF.Sqrt(vxRL*vxRL + vyRL*vyRL), 0.5f);
                float spRR = MathF.Max(MathF.Sqrt(vxRR*vxRR + vyRR*vyRR), 0.5f);

                // Slip angle = atan2(lateral vel, forward vel) - steer angle
                float alphaTargetFL = MathF.Atan2(vyFL, MathF.Abs(vxFL)) - deltaFL;
                float alphaTargetFR = MathF.Atan2(vyFR, MathF.Abs(vxFR)) - deltaFR;
                float alphaTargetRL = MathF.Atan2(vyRL, MathF.Abs(vxRL));
                float alphaTargetRR = MathF.Atan2(vyRR, MathF.Abs(vxRR));

                // Slip relaxation per wheel
                TireModel.RelaxAngle(ref Wheels[0].alphaLag, alphaTargetFL, spFL, dt, P.relaxLength);
                TireModel.RelaxAngle(ref Wheels[1].alphaLag, alphaTargetFR, spFR, dt, P.relaxLength);
                TireModel.RelaxAngle(ref Wheels[2].alphaLag, alphaTargetRL, spRL, dt, P.relaxLength);
                TireModel.RelaxAngle(ref Wheels[3].alphaLag, alphaTargetRR, spRR, dt, P.relaxLength);

                float[] fxDelivered = new float[4];
                float[] fyDelivered = new float[4];

                // ── Solve 4-Wheel Rotational Dynamics: Implicit Coulomb Backward Euler ──
                // Solves: Iw * (wNew - w0) / dt = Td - Tb_coulomb(wNew) - Rw * Fx(wNew)
                // guaranteeing identical final contact force Fx(wNew) in wheel angular momentum and chassis integration.
                for (int i = 0; i < 4; i++)
                {
                    float td = tDrives[i];
                    float tb = tBrakes[i];
                    float vW = vWheels[i];
                    float fz = loads[i];
                    float mu = mus[i];
                    float fxMax = mu * fz;
                    double iwOverDt = Math.Max((double)Wheels[i].inertia, 0.01) / (double)dt;
                    double w0 = Wheels[i].omega;
                    float alphaLag = Wheels[i].alphaLag;

                    if (fz <= 0.001f)
                    {
                        // ── Airborne / Unloaded Wheel ──
                        // Zero tyre contact forces (Fx = 0, Fy = 0, Reaction Torque = 0).
                        // Exact Coulomb differential inclusion at w = 0: |tauNeed| <= tb -> holds cleanly at 0.
                        double tauNeed = (double)td + iwOverDt * w0;
                        double wAirNew;
                        double appliedTb;
                        if (Math.Abs(tauNeed) <= (double)tb)
                        {
                            wAirNew = 0.0;
                            appliedTb = tauNeed;
                        }
                        else
                        {
                            double dirSign = tauNeed > 0.0 ? 1.0 : -1.0;
                            appliedTb = dirSign * (double)tb;
                            wAirNew = w0 + ((double)td - appliedTb) / iwOverDt;
                        }

                        Wheels[i].omega = (float)wAirNew;
                        Wheels[i].kappa = TireModel.CalcSlipRatio(Wheels[i].omega, vW, rTire);
                        Wheels[i].driveTorque = td;
                        Wheels[i].brakeTorque = tb;
                        Wheels[i].appliedBrakeTorque = (float)appliedTb;
                        Wheels[i].reactionTorque = 0f;
                        Wheels[i].netTorque = (float)((double)td - appliedTb);
                        Wheels[i].fx = 0f;
                        Wheels[i].fy = 0f;
                        fxDelivered[i] = 0f;
                        fyDelivered[i] = 0f;
                    }
                    else
                    {
                        // ── Ground Contact Wheel: Coulomb Complementarity Backward Euler Root Solve ──
                        float capRear = (P.rearLateralReserve > 0f && (i == 2 || i == 3) && td > 0f) ? fxMax * maxRearLongFrac : 0f;

                        // Evaluate exact contact reaction torque at omega = 0 to test Coulomb static/capture inclusion:
                        // Caliper static friction can arrest/hold omega_new = 0 iff |Td + tauReact(0) + (Iw/dt)*w0| <= Tb.
                        float kappaZero = TireModel.CalcSlipRatio(0f, vW, rTire);
                        var (fxZero, fyZero) = TireModel.CombinedForces(P, kappaZero, alphaLag, fxMax, fxMax, capRear);
                        double tauReactZero = -(double)fxZero * (double)rTire;
                        double tauNeed = (double)td + tauReactZero + iwOverDt * w0;

                        if (Math.Abs(tauNeed) <= (double)tb)
                        {
                            double appliedTb = tauNeed;
                            Wheels[i].omega = 0f;
                            Wheels[i].kappa = kappaZero;
                            Wheels[i].driveTorque = td;
                            Wheels[i].brakeTorque = tb;
                            Wheels[i].appliedBrakeTorque = (float)appliedTb;
                            Wheels[i].reactionTorque = (float)tauReactZero;
                            Wheels[i].netTorque = (float)((double)td - appliedTb + tauReactZero);
                            Wheels[i].fx = fxZero;
                            Wheels[i].fy = fyZero;
                            fxDelivered[i] = fxZero;
                            fyDelivered[i] = fyZero;
                        }
                        else
                        {
                            // Active rotation strictly on side dirSign = sign(tauNeed):
                            // R(delta) = (Iw/dt)*delta - (Td - dirSign*Tb) + Rw*Fx(w0 + delta) = 0
                            // Guaranteed: at delta = -w0 (w=0), dirSign * R(-w0) = -(|tauNeed| - Tb) < 0.
                            double dirSign = tauNeed > 0.0 ? 1.0 : -1.0;
                            double appliedTb = dirSign * (double)tb;
                            double extTorque = (double)td - appliedTb;

                            double EvalResidual(double delta, out float fxOut, out float fyOut, out float kappaOut)
                            {
                                float wCand = (float)(w0 + delta);
                                kappaOut = TireModel.CalcSlipRatio(wCand, vW, rTire);
                                (fxOut, fyOut) = TireModel.CombinedForces(P, kappaOut, alphaLag, fxMax, fxMax, capRear);
                                return iwOverDt * delta - extTorque + (double)rTire * fxOut;
                            }

                            // Analytic outer bound from |Fx| <= fxMax guarantees a sign-changing bracket [lo, hi]
                            double maxDelta = (Math.Abs(extTorque) + (double)rTire * fxMax) / iwOverDt + 1e-3;
                            double dZero = -w0;
                            double lo, hi;
                            if (dirSign > 0.0)
                            {
                                lo = dZero;
                                hi = Math.Max(0.0, dZero) + maxDelta;
                                for (int ex = 0; ex < 8 && EvalResidual(hi, out _, out _, out _) < 0.0; ex++)
                                    hi = lo + 2.0 * (hi - lo);
                            }
                            else
                            {
                                hi = dZero;
                                lo = Math.Min(0.0, dZero) - maxDelta;
                                for (int ex = 0; ex < 8 && EvalResidual(lo, out _, out _, out _) > 0.0; ex++)
                                    lo = hi - 2.0 * (hi - lo);
                            }

                            double dCur = Math.Clamp(0.0, lo, hi);
                            if (dCur <= lo || dCur >= hi) dCur = 0.5 * (lo + hi);

                            double fCur = EvalResidual(dCur, out float fxFinal, out float fyFinal, out float kappaFinal);
                            double tol = Math.Max(1e-5, 1e-6 * (Math.Abs(extTorque) + (double)rTire * fxMax));
                            double prevWidth = hi - lo;
                            int slowProgress = 0;

                            for (int it = 0; it < 24; it++)
                            {
                                if (Math.Abs(fCur) <= tol || (hi - lo) <= 1e-7 * (1.0 + Math.Abs(w0 + dCur)))
                                    break;

                                if (fCur < 0.0) lo = dCur;
                                else hi = dCur;

                                double curWidth = hi - lo;
                                bool forceBisect = false;
                                if (curWidth > 0.7 * prevWidth)
                                {
                                    slowProgress++;
                                    if (slowProgress >= 2) { forceBisect = true; slowProgress = 0; }
                                }
                                else slowProgress = 0;
                                prevWidth = curWidth;

                                double dNext = 0.5 * (lo + hi);
                                if (!forceBisect)
                                {
                                    double eps = Math.Max(1e-4, 1e-4 * (1.0 + Math.Abs(w0 + dCur)));
                                    double fPert = EvalResidual(dCur + eps, out _, out _, out _);
                                    double dRdD = (fPert - fCur) / eps;
                                    if (dRdD > iwOverDt * 0.25)
                                    {
                                        double cand = dCur - fCur / dRdD;
                                        if (cand > lo && cand < hi) dNext = cand;
                                    }
                                }

                                if (Math.Abs(dNext - dCur) <= 1e-10) break;
                                dCur = dNext;
                                fCur = EvalResidual(dCur, out fxFinal, out fyFinal, out kappaFinal);
                            }

                            float wNew = (float)(w0 + dCur);
                            float tauReactFinal = -fxFinal * rTire;

                            Wheels[i].omega = wNew;
                            Wheels[i].kappa = kappaFinal;
                            Wheels[i].driveTorque = td;
                            Wheels[i].brakeTorque = tb;
                            Wheels[i].appliedBrakeTorque = (float)appliedTb;
                            Wheels[i].reactionTorque = tauReactFinal;
                            Wheels[i].netTorque = (float)(extTorque + (double)tauReactFinal);
                            Wheels[i].fx = fxFinal;
                            Wheels[i].fy = fyFinal;
                            fxDelivered[i] = fxFinal;
                            fyDelivered[i] = fyFinal;
                        }
                    }

                    // Slip relaxation per wheel
                    TireModel.RelaxKappa(ref Wheels[i].kappaLag, Wheels[i].kappa, MathF.Abs(vW), dt, P.relaxLength);
                }

                float fxFL = fxDelivered[0];
                float fxFR = fxDelivered[1];
                float fxRL = fxDelivered[2];
                float fxRR = fxDelivered[3];

                float fyFL = fyDelivered[0];
                float fyFR = fyDelivered[1];
                float fyRL = fyDelivered[2];
                float fyRR = fyDelivered[3];

                float fxMaxFL = muFL * FzFL; float fxMaxFR = muFR * FzFR;

                // Rear traction telemetry (combined rear)
                float rearFxTotal = MathF.Abs(fxRL) + MathF.Abs(fxRR);
                float rearFxMax   = fxMaxRL + fxMaxRR;
                RearTractionUse = rearFxTotal / MathF.Max(rearFxMax, 1f);

                // Rear lateral grip scale telemetry from Pacejka '96 Gyk weighting
                float gykRL = TireModel.Gyk(Wheels[2].kappa, Wheels[2].alphaLag);
                float gykRR = TireModel.Gyk(Wheels[3].kappa, Wheels[3].alphaLag);
                RearLateralGripScale = (gykRL + gykRR) * 0.5f;

                Wheels[0].fx = fxFL; Wheels[0].fy = fyFL;
                Wheels[1].fx = fxFR; Wheels[1].fy = fyFR;
                Wheels[2].fx = fxRL; Wheels[2].fy = fyRL;
                Wheels[3].fx = fxRR; Wheels[3].fy = fyRR;

                // Cache per-wheel forces
                FxFL = fxFL; FxFR = fxFR; FxRL = fxRL; FxRR = fxRR;
                FyFL = fyFL; FyFR = fyFR; FyRL = fyRL; FyRR = fyRR;

                // ── Resolve front wheel forces into body frame ────────────────────
                // Body-frame forces from each wheel (using cdFL, sdFL, cdFR, sdFR computed above)

                // Body-frame forces from each wheel
                float fxBodyFL = fxFL * cdFL - fyFL * sdFL;
                float fyBodyFL = fxFL * sdFL + fyFL * cdFL;
                float fxBodyFR = fxFR * cdFR - fyFR * sdFR;
                float fyBodyFR = fxFR * sdFR + fyFR * cdFR;

                // Rolling drag per wheel scaled by surfaceDrag
                float avgSurfaceDrag = (surfaceDragFL + surfaceDragFR + surfaceDragRL + surfaceDragRR) * 0.25f;
                float rolling = MathF.Abs(Vx) > 0.1f ? MathF.Sign(Vx) * P.rollingRes * P.mass * 9.81f * avgSurfaceDrag : 0f;

                // Longitudinal gravity component: mass * g * sin(pitch)
                // positive pitch (uphill) opposes forward motion (-); downhill assists (+)
                float fGravLong = -P.mass * g * MathF.Sin(trackPitchRad);

                float fxBody = fxBodyFL + fxBodyFR + fxRL + fxRR - drag - rolling + fGravLong;
                float fyBody = fyBodyFL + fyBodyFR + fyRL + fyRR;
                lastFxBody = fxBody;

                // Yaw moment: front axle force × a, rear axle force × (-b)
                // Lateral moment arm: left wheels +twF/twR, right wheels -twF/twR
                // Using (x, y) x (Fx, Fy) = x*Fy - y*Fx: left wheel (+tw) fx gives -tw*fx yaw moment!
                float mzFront = a  * (fyBodyFL + fyBodyFR)
                            - twF * (fxBodyFL - fxBodyFR);  // asymmetric Fx contribution
                float mzRear  = -b * (fyRL + fyRR)
                            - twR * (fxRL - fxRR);           // diff torque yaw moment
                float mz = mzFront + mzRear;

                // Aerodynamic destabilizing yaw moment under DRS cornering:
                // With front downforce active and rear downforce collapsed, the aerodynamic Center of Pressure (CoP)
                // sits far ahead of the CG. This generates an unstable divergence moment directly into the yaw direction!
                if (drsTurnSeverity > 0.01f)
                {
                    float qAero = 0.5f * P.rho * MathF.Max(0f, Vx) * MathF.Max(0f, Vx);
                    float turnDir = MathF.Abs(steer) > 0.05f ? MathF.Sign(steer) : (MathF.Abs(Vy) > 0.1f ? -MathF.Sign(Vy) : 0f);
                    float drsUnstableMoment = turnDir * (qAero * 1.6f * a * drsTurnSeverity);
                    mz += drsUnstableMoment;
                }

                FyFrontTotal = fyBodyFL + fyBodyFR;
                FyRearTotal  = fyRL + fyRR;
                fyBodyReal = fyBody;
                ayBody     = fyBody / P.mass;

                // Spin recovery yaw damping (disabled when turning with DRS open so car slides away)
                bool spinDampActive = MathF.Abs(beta) > P.spinBetaThreshold && drsTurnSeverity < 0.2f;
                SpinYawDampingActive = spinDampActive;
                if (spinDampActive)
                    mz -= P.spinYawDamping * R;

                // ── Euler integration ────────────────────────────────────────────
                float prevVx = Vx;
                Vx += (fxBody / P.mass + Vy * R) * dt;
                Vy += (fyBody / P.mass - Vx * R) * dt;
                R  += (mz / P.yawInertia) * dt;
                Ax += (fxBody / P.mass - Ax) * MathF.Min(1f, dt * 20f);

                float currentSpeed = MathF.Sqrt(Vx * Vx + Vy * Vy);
                LastLongClampImpulse = 0f;

                if (PT.Gear == -1)
                {
                    if (Vx < -11f) Vx = -11f; // ~40 km/h reverse limit
                    if (prevVx <= 0.001f && Vx > 0f && MathF.Abs(trackPitchRad) < 0.01f && effectiveBrake > 0.05f && reverseDemand <= 0f)
                    {
                        LastLongClampImpulse = P.mass * (0f - Vx);
                        Vx = 0f;
                    }
                }
                else
                {
                    // In forward gears, only clamp zero-crossing overshoot when stopping forward travel on flat ground;
                    // rolling backward at speed under brakes decelerates smoothly via tyres without teleporting Vx = 0.
                    if (prevVx >= -0.001f && Vx < 0f && MathF.Abs(trackPitchRad) < 0.01f && (isBrakingActive || currentSpeed < 0.5f))
                    {
                        LastLongClampImpulse = P.mass * (0f - Vx);
                        Vx = 0f;
                    }
                }

                if (isBrakingActive)
                {
                    float decelG = -fxBody / (P.mass * g);
                    if (decelG > currentBrakingDecelG)
                        currentBrakingDecelG = decelG;
                    lastBrakingPeakDecelG = currentBrakingDecelG;
                }

                // ── Low-speed kinematic blend & reverse kinematics ───────────────
                if (PT.Gear == -1)
                {
                    // Kinematic reverse: perfectly stable reversing without caster oscillation
                    float rKin = Vx * MathF.Tan(finalSteerAngle) / L;
                    R  = rKin;
                    Vy = 0f;
                }
                else if (currentSpeed < P.vBlend && MathF.Abs(R) < 1.0f && MathF.Abs(Vy) < 1.5f)
                {
                    // Forward low-speed kinematic blend (only when driving normally forward at low speed)
                    if (Vx <= 0f && throttle < 0.05f)
                    {
                        float rKin = Vx * MathF.Tan(finalSteerAngle) / L;
                        R  = rKin;
                        Vy = 0f;
                    }
                    else if (Vx > 0f)
                    {
                        float w    = Math.Clamp(Vx / P.vBlend, 0f, 1f);
                        float rKin = Vx * MathF.Tan(finalSteerAngle) / L;
                        // Timestep-consistent exponential blend toward kinematic bicycle tracking below vBlend
                        float blendAlpha = 1f - MathF.Exp(-30f * (1f - w) * dt);
                        R  += (rKin - R) * blendAlpha;
                        Vy *= (1f - blendAlpha);
                    }
                }

                // ── World integration ─────────────────────────────────────────────
                Yaw -= R * dt;
                float sinY = MathF.Sin(Yaw), cosY = MathF.Cos(Yaw);
                X += (Vx * sinY - Vy * cosY) * dt;
                Z += (Vx * cosY + Vy * sinY) * dt;
            }
        }
    }

