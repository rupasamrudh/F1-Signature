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

            // Braking performance metrics
            public float currentBrakingDecelG;
            public float lastBrakingPeakDecelG;
            public float initialBrakeFrontN;
            public float initialBrakeRearN;
            bool isBrakingActive;

            public VehicleDynamics(CarParams p)
            {
                P = p;
                for (int i = 0; i < 4; i++)
                {
                    Wheels[i].inertia = P.wheelInertia;
                    Wheels[i].radius  = P.tireRadius;
                }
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
                Vx = 0f; Vy = 0f; R = 0f; Ax = 0f; ayBody = 0f; fyBodyReal = 0f;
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
                isBrakingActive = false;
                foreach (var w in Wheels)
                {
                    w.Reset();
                    w.inertia = P.wheelInertia;
                    w.radius  = P.tireRadius;
                }
                PT.Reset();
                Aero.Reset();
            }

            public void Step(float dt, float steer, float throttle, float brake)
            {
                const float g    = 9.81f;
                float L  = P.wheelbase;
                float a  = L * (1f - P.frontWeightFrac);  // CG to front axle
                float b  = L * P.frontWeightFrac;          // CG to rear axle
                float twF = P.trackWidthF * 0.5f;
                float twR = P.trackWidthR * 0.5f;

                float speed = MathF.Max(MathF.Sqrt(Vx * Vx + Vy * Vy), 0.5f);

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

                // ── Per-wheel vertical loads ───────────────────────────────────────
                // Scale normal static load by cos(pitch)
                // TODO: crest/dip load changes (d^2z/ds^2 * Vx^2) placeholder
                float cosPitch = MathF.Cos(trackPitchRad);
                float fzFStatic = P.mass * g * b / L * cosPitch;
                float fzRStatic = P.mass * g * a / L * cosPitch;

                // Longitudinal load transfer (pitch)
                float fzLongTransfer = P.mass * Ax * P.cgHeight / L;

                // Lateral load transfer (roll), split front/rear by roll stiffness fraction
                float fzLatTotal     = P.mass * ayBody * P.cgHeight;
                float fzLatFront     = fzLatTotal * P.rollStiffnessFront / P.trackWidthF;
                float fzLatRear      = fzLatTotal * (1f - P.rollStiffnessFront) / P.trackWidthR;

                // Compose axle loads (conserving total axle vertical force)
                float fzFAxleTotal = MathF.Max(0f, fzFStatic + fzFAero - fzLongTransfer);
                float fzRAxleTotal = MathF.Max(0f, fzRStatic + fzRAero + fzLongTransfer);

                // Bilateral axle load conservation with progressive unloading down to minWheelLoad (0 N)
                float minL = MathF.Max(0f, P.minWheelLoad);

                // Front axle:
                if (fzFAxleTotal <= minL * 2f)
                {
                    FzFL = fzFAxleTotal * 0.5f;
                    FzFR = fzFAxleTotal * 0.5f;
                }
                else
                {
                    float rawFL = fzFAxleTotal * 0.5f - fzLatFront;
                    float rawFR = fzFAxleTotal * 0.5f + fzLatFront;
                    if (rawFL <= minL)
                    {
                        FzFL = minL;
                        FzFR = fzFAxleTotal - minL;
                    }
                    else if (rawFR <= minL)
                    {
                        FzFR = minL;
                        FzFL = fzFAxleTotal - minL;
                    }
                    else
                    {
                        FzFL = rawFL;
                        FzFR = rawFR;
                    }
                }

                // Rear axle:
                if (fzRAxleTotal <= minL * 2f)
                {
                    FzRL = fzRAxleTotal * 0.5f;
                    FzRR = fzRAxleTotal * 0.5f;
                }
                else
                {
                    float rawRL = fzRAxleTotal * 0.5f - fzLatRear;
                    float rawRR = fzRAxleTotal * 0.5f + fzLatRear;
                    if (rawRL <= minL)
                    {
                        FzRL = minL;
                        FzRR = fzRAxleTotal - minL;
                    }
                    else if (rawRR <= minL)
                    {
                        FzRR = minL;
                        FzRL = fzRAxleTotal - minL;
                    }
                    else
                    {
                        FzRL = rawRL;
                        FzRR = rawRR;
                    }
                }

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

                float uSpeed = MathF.Max(0f, Vx) / P.speedSteerRefSpeed;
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
                deltaFL = Math.Clamp(deltaFL + DeltaAssist, -P.maxSteerAngle, P.maxSteerAngle);
                deltaFR = Math.Clamp(deltaFR + DeltaAssist, -P.maxSteerAngle, P.maxSteerAngle);
                steerAngleFL = deltaFL;
                steerAngleFR = deltaFR;
                finalSteerAngle = (deltaFL + deltaFR) * 0.5f;

                // ── Brake-while-cornering coupling ────────────────────────────────
                // Use steer fraction only (measured lateral G is one frame behind and introduces noise).
                // steerFraction is C0-continuous: smooth monotone ramp from 0 to 1 as steer input increases.
                float steerFraction = MathF.Abs(steerAngle) / MathF.Max(P.maxSteerAngle, 0.01f);
                float cornerFactor  = 1f - P.brakeCornerCut * Math.Clamp(steerFraction, 0f, 1f);

                // ── Brakes ────────────────────────────────────────────────────────
                float effectiveBrake = PT.Gear == -1 ? 0f : brake;
                var (bFL, bFR, bRL, bRR) = BrakeModel.Compute(
                    P, effectiveBrake, cornerFactor,
                    FzFL, FzFR, FzRL, FzRR,
                    muFL, muFR, muRLBase, muRRBase);

                if (effectiveBrake > 0.1f)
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

                // ── Powertrain & Reverse Gear Engagement ────────────────────────
                // When stopped or near stopped (speed < 0.8 m/s) and brake is held without throttle, engage reverse
                float forwardThrottle = throttle;
                float reverseDemand = 0f;
                if (brake > 0.1f && throttle < 0.05f)
                {
                    if (PT.Gear == -1)
                    {
                        reverseDemand = brake;
                    }
                    else if (speed < 0.8f && PT.Gear <= 1)
                    {
                        PT.Gear = -1; // Engage Reverse
                        reverseDemand = brake;
                    }
                }
                else if (throttle > 0.05f)
                {
                    if (PT.Gear == -1)
                    {
                        PT.Gear = 1; // Shift back to 1st gear on forward throttle
                    }
                }

                var (rawWheelTorque, _, _) = Powertrain.Step(P, PT, forwardThrottle, Vx, dt, FzRL, FzRR, Wheels[2].omega, Wheels[3].omega);
                if (PT.Gear == -1)
                {
                    // In reverse: deliver backwards drive torque capped to reverse top speed (~40 km/h)
                    float revCap = Vx < -11f ? 0f : 1f;
                    rawWheelTorque = -reverseDemand * 4500f * revCap;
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

                // Sideslip & oversteer protection for Traction Control:
                // If the rear steps out sideways (beta > 3 deg), smoothly modulate drive torque so rear tires regain lateral grip
                float betaDegCurrent = MathF.Abs(beta * (180f / MathF.PI));
                if (betaDegCurrent > 3.0f)
                {
                    float betaExcess = (betaDegCurrent - 3.0f) / 4.0f; // 0 at 3 deg, 1 at 7 deg
                    float oversteerTcCut = 1.0f / (1.0f + betaExcess * betaExcess * 2.5f);
                    tcFactor *= oversteerTcCut;
                }

                // Corner exit protection: scale drive torque by current rear lateral grip scale when steering or lateral G is non-zero
                float cornerExitScale = 1.0f;
                if (MathF.Abs(steer) > 0.01f || MathF.Abs(ayBody) > 0.5f)
                {
                    cornerExitScale = Math.Clamp(RearLateralGripScale, 0.75f, 1.0f);
                }

                float effectiveTorque = rawWheelTorque * tcFactor * cornerExitScale;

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

                // Limited slip differential (diffLockFrac)
                // Slower wheel gets extra drive torque in proportion to speed difference, capped by diffLockFrac
                float deltaOmega = Wheels[2].omega - Wheels[3].omega;
                float avgOmega   = MathF.Max(MathF.Abs((Wheels[2].omega + Wheels[3].omega) * 0.5f), 1.0f);
                float normDiff   = Math.Clamp(deltaOmega / avgOmega, -1f, 1f);
                float transferFrac = Math.Clamp(normDiff * 1.5f, -P.diffLockFrac, P.diffLockFrac);

                float torqueRL = effectiveTorque * (0.5f - 0.5f * transferFrac);
                float torqueRR = effectiveTorque * (0.5f + 0.5f * transferFrac);

                // Compute physical Brake Torques for each wheel
                float[] slips = { slipFL, slipFR, slipRL, slipRR };
                float[] loads = { FzFL, FzFR, FzRL, FzRR };
                float[] mus   = { muFL, muFR, muRL, muRR };
                var (tbFL, tbFR, tbRL, tbRR) = BrakeModel.ComputeBrakeTorques(
                    P, effectiveBrake, cornerFactor, rTire, slips, loads, mus);

                float[] vWheels = { vWheelFL, vWheelFR, vWheelRL, vWheelRR };
                float[] tDrives = { 0f, 0f, torqueRL, torqueRR };
                float[] tBrakes = { tbFL, tbFR, tbRL, tbRR };

                float[] fxDelivered = new float[4];

                // ── Solve 4-Wheel Rotational Dynamics: I * d(omega)/dt = Tdrive - Tbrake - Fx * R ──
                for (int i = 0; i < 4; i++)
                {
                    float td = tDrives[i];
                    float tb = tBrakes[i];
                    float vW = vWheels[i];
                    float fz = loads[i];
                    float mu = mus[i];
                    float fxMax = mu * fz;
                    float w0 = Wheels[i].omega;

                    if (i < 2 && tb <= 0.001f)
                    {
                        // Free-rolling undriven front wheel follows road speed with zero contact drag
                        Wheels[i].omega = vW / rTire;
                        Wheels[i].kappa = 0f;
                        Wheels[i].driveTorque = 0f;
                        Wheels[i].brakeTorque = 0f;
                        Wheels[i].reactionTorque = 0f;
                        Wheels[i].netTorque = 0f;
                        Wheels[i].fx = 0f;
                        fxDelivered[i] = 0f;
                        TireModel.RelaxKappa(ref Wheels[i].kappaLag, 0f, MathF.Abs(vW), dt, P.relaxLength);
                        continue;
                    }

                    // Caliper brake torque always acts to oppose rotational motion
                    float brakeDir = MathF.Sign(w0);
                    if (MathF.Abs(w0) < 0.001f)
                    {
                        brakeDir = MathF.Sign(td); // Resist applied drive torque when stationary
                    }
                    float appliedBrakeTorque = brakeDir * tb;

                    if (fz <= 0.001f)
                    {
                        // ── Airborne / Unloaded Wheel ──
                        // Zero tyre contact forces: Fx = 0, Fy = 0, Reaction Torque = 0
                        // Rotates purely according to Newton-Euler rigid body angular acceleration
                        float netT = td - appliedBrakeTorque;
                        if (tb > 0.01f && MathF.Abs(w0) > 0.001f && MathF.Sign(w0 + (netT * invIw) * dt) != MathF.Sign(w0))
                        {
                            Wheels[i].omega = 0f;
                        }
                        else
                        {
                            Wheels[i].omega += (netT * invIw) * dt;
                        }

                        Wheels[i].kappa = TireModel.CalcSlipRatio(Wheels[i].omega, vW, rTire);
                        Wheels[i].driveTorque = td;
                        Wheels[i].brakeTorque = tb;
                        Wheels[i].reactionTorque = 0f;
                        Wheels[i].netTorque = td - appliedBrakeTorque;
                        Wheels[i].fx = 0f;
                        Wheels[i].fy = 0f;
                        fxDelivered[i] = 0f;
                    }
                    else
                    {
                        // ── Ground Contact Wheel (Semi-Implicit Physical Solution) ──
                        float cKappa = MathF.Max(P.pacBx * fxMax, 1000f);
                        float denomV = MathF.Max(MathF.Abs(vW), MathF.Max(MathF.Abs(rTire * w0), 0.5f));
                        float dFx_dOmega = cKappa * (rTire / denomV);

                        float kappa0 = TireModel.CalcSlipRatio(w0, vW, rTire);
                        float fx0 = TireModel.Longitudinal(P, kappa0, fxMax);
                        float tauReact0 = -fx0 * rTire;

                        float netTorque0 = td - appliedBrakeTorque + tauReact0;

                        // Semi-implicit stabilizing denominator: eliminates stiff ODE numerical chatter
                        float dOmega = netTorque0 / (Wheels[i].inertia / dt + rTire * rTire * dFx_dOmega);
                        float wNew = w0 + dOmega;

                        // Physical wheel lockup / standstill condition:
                        if (tb > 0.1f && MathF.Abs(w0) > 0.01f && MathF.Sign(wNew) != MathF.Sign(w0))
                        {
                            // Braking torque brought wheel through zero
                            // If brake torque exceeds available tyre grip torque capacity, wheel locks solid at 0!
                            if (tb >= fxMax * rTire * 0.90f)
                            {
                                wNew = 0f;
                            }
                        }
                        else if (MathF.Abs(wNew) < 0.2f && MathF.Abs(vW) < 0.2f && tb > 0.1f)
                        {
                            wNew = 0f; // Standstill hold
                        }

                        Wheels[i].omega = wNew;
                        float kappaFinal = TireModel.CalcSlipRatio(wNew, vW, rTire);
                        Wheels[i].kappa = kappaFinal;

                        float fxDeliv = TireModel.Longitudinal(P, kappaFinal, fxMax);
                        if (P.rearLateralReserve > 0f && (i == 2 || i == 3) && td > 0f)
                        {
                            float capRear = fxMax * maxRearLongFrac;
                            fxDeliv = Math.Clamp(fxDeliv, -capRear, capRear);
                        }
                        float tauReactFinal = -fxDeliv * rTire;

                        Wheels[i].driveTorque = td;
                        Wheels[i].brakeTorque = tb;
                        Wheels[i].reactionTorque = tauReactFinal;
                        Wheels[i].netTorque = td - appliedBrakeTorque + tauReactFinal;
                        fxDelivered[i] = fxDeliv;
                    }

                    // Slip relaxation per wheel
                    TireModel.RelaxKappa(ref Wheels[i].kappaLag, Wheels[i].kappa, MathF.Abs(vW), dt, P.relaxLength);
                }

                float fxFL = fxDelivered[0];
                float fxFR = fxDelivered[1];
                float fxRL = fxDelivered[2];
                float fxRR = fxDelivered[3];

                float fxMaxFL = muFL * FzFL; float fxMaxFR = muFR * FzFR;
                float fxMaxRL = muRL * FzRL; float fxMaxRR = muRR * FzRR;

                // Rear traction telemetry (combined rear)
                float rearFxTotal = MathF.Abs(fxRL) + MathF.Abs(fxRR);
                float rearFxMax   = fxMaxRL + fxMaxRR;
                RearTractionUse = rearFxTotal / MathF.Max(rearFxMax, 1f);

                // ── Slip angles per wheel ─────────────────────────────────────────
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

                // ── Lateral tire forces ───────────────────────────────────────────
                float ellipFL = TireModel.EllipseScale(fxFL, fxMaxFL, P.lateralGripFloor);
                float ellipFR = TireModel.EllipseScale(fxFR, fxMaxFR, P.lateralGripFloor);
                float ellipRL = TireModel.EllipseScale(fxRL, fxMaxRL, P.lateralGripFloor);
                float ellipRR = TireModel.EllipseScale(fxRR, fxMaxRR, P.lateralGripFloor);

                RearLateralGripScale = (ellipRL + ellipRR) * 0.5f;

                float fyRawFL = -TireModel.Lateral(P, Wheels[0].alphaLag, muFL * FzFL);
                float fyRawFR = -TireModel.Lateral(P, Wheels[1].alphaLag, muFR * FzFR);
                float fyRawRL = -TireModel.Lateral(P, Wheels[2].alphaLag, muRL * FzRL);
                float fyRawRR = -TireModel.Lateral(P, Wheels[3].alphaLag, muRR * FzRR);

                float fyFL = fyRawFL * ellipFL;
                float fyFR = fyRawFR * ellipFR;
                float fyRL = fyRawRL * ellipRL;
                float fyRR = fyRawRR * ellipRR;

                // Friction ellipse de-rating on longitudinal force under lateral slip
                float EllipseX(float fy, float fyMax, float fx)
                {
                    if (fyMax <= 1f) return 0f;
                    float k = Math.Clamp(MathF.Abs(fy) / fyMax, 0f, 1f);
                    float scale = MathF.Sqrt(MathF.Max(0f, 1f - k * k));
                    return fx * MathF.Max(scale, 0.40f);
                }
                fxFL = EllipseX(fyFL, fxMaxFL, fxFL);
                fxFR = EllipseX(fyFR, fxMaxFR, fxFR);
                fxRL = EllipseX(fyRL, fxMaxRL, fxRL);
                fxRR = EllipseX(fyRR, fxMaxRR, fxRR);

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
                if (MathF.Abs(beta) > P.spinBetaThreshold && drsTurnSeverity < 0.2f)
                    mz -= P.spinYawDamping * R;

                // ── Euler integration ────────────────────────────────────────────
                Vx += (fxBody / P.mass + Vy * R) * dt;
                Vy += (fyBody / P.mass - Vx * R) * dt;
                R  += (mz / P.yawInertia) * dt;
                Ax += (fxBody / P.mass - Ax) * MathF.Min(1f, dt * 20f);

                float currentSpeed = MathF.Sqrt(Vx * Vx + Vy * Vy);

                if (PT.Gear == -1)
                {
                    if (Vx < -11f) Vx = -11f; // ~40 km/h reverse limit
                }
                else
                {
                    // Only clamp backwards creep when the car is essentially stationary (< 0.5 m/s) and not in a dynamic slide/spin.
                    // During a high-speed spin or slide, backwards body velocity (Vx < 0) is physically expected as the vehicle rotates.
                    if (Vx < 0f && currentSpeed < 0.5f && MathF.Abs(R) < 0.5f)
                    {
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
                        R  = rKin + (R - rKin) * w;
                        Vy *= w;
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

