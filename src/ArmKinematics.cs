using System;
using UnityEngine;

namespace UmbilicalArm
{
    public enum ReachStatus : byte
    {
        Reachable = 0,
        NearLimit = 1,
        OutOfReach = 2
    }

    /// <summary>
    /// Double-precision 3D vector struct for allocation-free, floating-point-stable kinematics.
    /// </summary>
    public struct Vec3d
    {
        public double x;
        public double y;
        public double z;

        public Vec3d(double x, double y, double z)
        {
            this.x = x;
            this.y = y;
            this.z = z;
        }

        public static Vec3d FromUnity(Vector3 v) => new Vec3d(v.x, v.y, v.z);
        public Vector3 ToUnity() => new Vector3((float)x, (float)y, (float)z);

        public double SqrMagnitude => x * x + y * y + z * z;
        public double Magnitude => Math.Sqrt(x * x + y * y + z * z);

        public static Vec3d operator +(Vec3d a, Vec3d b) => new Vec3d(a.x + b.x, a.y + b.y, a.z + b.z);
        public static Vec3d operator -(Vec3d a, Vec3d b) => new Vec3d(a.x - b.x, a.y - b.y, a.z - b.z);
        public static Vec3d operator *(Vec3d a, double s) => new Vec3d(a.x * s, a.y * s, a.z * s);

        public static double Dot(Vec3d a, Vec3d b) => a.x * b.x + a.y * b.y + a.z * b.z;

        public static Vec3d Cross(Vec3d a, Vec3d b)
        {
            return new Vec3d(
                a.y * b.z - a.z * b.y,
                a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x
            );
        }
    }

    /// <summary>
    /// Double-precision Hamilton quaternion matching Unity's AngleAxis convention exactly.
    /// </summary>
    public struct Quatd
    {
        public double x;
        public double y;
        public double z;
        public double w;

        public static readonly Quatd Identity = new Quatd(0.0, 0.0, 0.0, 1.0);

        public Quatd(double x, double y, double z, double w)
        {
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
        }

        public static Quatd FromUnity(Quaternion q) => new Quatd(q.x, q.y, q.z, q.w);
        public Quaternion ToUnity() => new Quaternion((float)x, (float)y, (float)z, (float)w);

        public static Quatd AxisAngle(Vec3d unitAxis, double rad)
        {
            double half = 0.5 * rad;
            double s = Math.Sin(half);
            double c = Math.Cos(half);
            return new Quatd(unitAxis.x * s, unitAxis.y * s, unitAxis.z * s, c);
        }

        public Quatd Conjugate() => new Quatd(-x, -y, -z, w);

        public Quatd Normalized()
        {
            double inv = 1.0 / Math.Sqrt(x * x + y * y + z * z + w * w);
            return new Quatd(x * inv, y * inv, z * inv, w * inv);
        }

        public static Quatd operator *(Quatd a, Quatd b)
        {
            return new Quatd(
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
            );
        }

        public Vec3d Rotate(Vec3d v)
        {
            double tx = 2.0 * (y * v.z - z * v.y);
            double ty = 2.0 * (z * v.x - x * v.z);
            double tz = 2.0 * (x * v.y - y * v.x);

            return new Vec3d(
                v.x + w * tx + (y * tz - z * ty),
                v.y + w * ty + (z * tx - x * tz),
                v.z + w * tz + (x * ty - y * tx)
            );
        }

        /// <summary>
        /// Returns rotation vector (axis * angleRad) that rotates current -> target in the same frame.
        /// </summary>
        public static Vec3d RotationError(Quatd current, Quatd target)
        {
            Quatd dq = target * current.Conjugate();
            if (dq.w < 0.0)
            {
                dq.x = -dq.x;
                dq.y = -dq.y;
                dq.z = -dq.z;
                dq.w = -dq.w;
            }

            double sinHalf = Math.Sqrt(dq.x * dq.x + dq.y * dq.y + dq.z * dq.z);
            if (sinHalf < 1e-10)
            {
                return new Vec3d(2.0 * dq.x, 2.0 * dq.y, 2.0 * dq.z);
            }

            double angle = 2.0 * Math.Atan2(sinHalf, dq.w);
            double scale = angle / sinHalf;
            return new Vec3d(dq.x * scale, dq.y * scale, dq.z * scale);
        }
    }

    /// <summary>
    /// Constant joint geometry & kinematic limits for a 6-DOF manipulator.
    /// </summary>
    public struct JointSpec
    {
        public Vec3d LocalOffset;
        public Vec3d LocalAxis;
        public double MinRad;
        public double MaxRad;
        public double MaxSpeedRad;
        public double MaxAccelRad;
        public bool Continuous;
    }

    /// <summary>
    /// Ultra-fast, zero-allocation 6-DOF Forward & Inverse Kinematics solver using
    /// adaptive Jacobian Damped Least Squares (DLS) with 6x6 Cholesky factorization.
    /// Runs entirely in armRoot local space with zero Unity Transform mutations during iteration.
    /// </summary>
    public sealed class ArmKinematics
    {
        public const int JointCount = 6;
        private const double DegToRad = Math.PI / 180.0;
        private const double RadToDeg = 180.0 / Math.PI;

        // Preset joint angles in degrees (canonical 0 = straight +Y).
        public static readonly double[] StowedPoseDeg = { 0.0, 82.0, -166.0, 0.0, 0.0, 0.0 };
        public static readonly double[] DeployedPoseDeg = { 0.0, 22.0, 88.0, -24.0, 0.0, 0.0 };
        public static readonly double[] StraightPoseDeg = { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 };

        private readonly JointSpec[] _joints = new JointSpec[JointCount];
        private Vec3d _tipLocalOffset;
        private Quatd _tipLocalRot = Quatd.Identity;
        private double _shoulderHeight;
        private double _maxShoulderReach;
        private double _upperLen;
        private double _lowerLen;
        private double _wristLen;

        // Preallocated zero-GC solver buffers.
        private readonly Vec3d[] _jPos = new Vec3d[JointCount];
        private readonly Vec3d[] _jAxis = new Vec3d[JointCount];
        private readonly double[] _J = new double[36];       // 6x6 Jacobian row-major
        private readonly double[] _A = new double[36];       // 6x6 J*J^T + lambda^2*I
        private readonly double[] _L = new double[36];       // 6x6 Cholesky lower triangle
        private readonly double[] _err = new double[6];      // 6D task error
        private readonly double[] _y = new double[6];        // Forward substitution scratch
        private readonly double[] _z = new double[6];        // Back substitution scratch
        private readonly double[] _dq = new double[6];       // Joint delta scratch
        private readonly double[] _workQ = new double[JointCount];
        private readonly double[] _bestQ = new double[JointCount];
        private readonly double[] _seedQ = new double[JointCount];

        public double MaxShoulderReach => _maxShoulderReach;
        public double ShoulderHeight => _shoulderHeight;

        public ArmKinematics()
        {
            ConfigureDefaultPTA1();
        }

        /// <summary>
        /// Initializes exact PTA-1 contract geometry as fallback or for standalone unit tests.
        /// </summary>
        public void ConfigureDefaultPTA1()
        {
            // Matches ASSET_CONTRACT.md Section 4 exactly, with realistic per-joint aerospace inertia.
            _joints[0] = new JointSpec
            {
                LocalOffset = new Vec3d(0.0, 0.30, 0.0),
                LocalAxis = new Vec3d(0.0, 1.0, 0.0),
                MinRad = -Math.PI,
                MaxRad = Math.PI,
                MaxSpeedRad = 32.0 * DegToRad,
                MaxAccelRad = 22.0 * DegToRad,
                Continuous = true
            };
            // J2 stays strictly <= +105 deg for PTA-1 (BVH first contact at +106.189 deg).
            _joints[1] = new JointSpec
            {
                LocalOffset = new Vec3d(0.0, 0.25, 0.0),
                LocalAxis = new Vec3d(1.0, 0.0, 0.0),
                MinRad = -20.0 * DegToRad,
                MaxRad = 105.0 * DegToRad,
                MaxSpeedRad = 26.0 * DegToRad,
                MaxAccelRad = 18.0 * DegToRad,
                Continuous = false
            };
            _joints[2] = new JointSpec
            {
                LocalOffset = new Vec3d(0.40, 2.40, 0.0),
                LocalAxis = new Vec3d(1.0, 0.0, 0.0),
                MinRad = -170.0 * DegToRad,
                MaxRad = 170.0 * DegToRad,
                MaxSpeedRad = 30.0 * DegToRad,
                MaxAccelRad = 26.0 * DegToRad,
                Continuous = false
            };
            // J4/J5 bounded to +/-90 deg (BVH-verified clear across full 169-sample 2D wrist grid).
            _joints[3] = new JointSpec
            {
                LocalOffset = new Vec3d(0.0, 2.20, 0.0),
                LocalAxis = new Vec3d(1.0, 0.0, 0.0),
                MinRad = -90.0 * DegToRad,
                MaxRad = 90.0 * DegToRad,
                MaxSpeedRad = 45.0 * DegToRad,
                MaxAccelRad = 55.0 * DegToRad,
                Continuous = false
            };
            _joints[4] = new JointSpec
            {
                LocalOffset = new Vec3d(0.0, 0.24, 0.0),
                LocalAxis = new Vec3d(0.0, 0.0, 1.0),
                MinRad = -90.0 * DegToRad,
                MaxRad = 90.0 * DegToRad,
                MaxSpeedRad = 45.0 * DegToRad,
                MaxAccelRad = 55.0 * DegToRad,
                Continuous = false
            };
            _joints[5] = new JointSpec
            {
                LocalOffset = new Vec3d(0.0, 0.24, 0.0),
                LocalAxis = new Vec3d(0.0, 1.0, 0.0),
                MinRad = -Math.PI,
                MaxRad = Math.PI,
                MaxSpeedRad = 60.0 * DegToRad,
                MaxAccelRad = 80.0 * DegToRad,
                Continuous = true
            };

            _tipLocalOffset = new Vec3d(0.0, 0.38, 0.0);
            _tipLocalRot = Quatd.Identity;
            RecomputeReachMetrics();
        }

        /// <summary>
        /// Calibrates exact local offsets directly from the loaded .mu transforms so
        /// kinematic math matches serialized geometry to sub-millimeter precision.
        /// </summary>
        public void ConfigureFromTransforms(Transform[] jointTransforms, Transform couplerTip)
        {
            ConfigureDefaultPTA1();
            if (jointTransforms == null || jointTransforms.Length < JointCount) return;

            for (int i = 0; i < JointCount; i++)
            {
                if (jointTransforms[i] != null)
                {
                    _joints[i].LocalOffset = Vec3d.FromUnity(jointTransforms[i].localPosition);
                }
            }

            if (couplerTip != null)
            {
                _tipLocalOffset = Vec3d.FromUnity(couplerTip.localPosition);
                _tipLocalRot = Quatd.FromUnity(couplerTip.localRotation).Normalized();
            }

            RecomputeReachMetrics();
        }

        /// <summary>
        /// Applies part-specific BVH-verified joint clearance bounds and angular speed scale.
        /// </summary>
        public void ConfigureLimitsAndSpeeds(
            double j2MinDeg,
            double j2MaxDeg,
            double j3LimitDeg,
            double j4LimitDeg,
            double j5LimitDeg,
            double speedScale)
        {
            double s = Math.Max(0.15, Math.Min(3.0, speedScale));
            // Acceleration scales slightly steeper (s^1.2) so heavy longer arms carry noticeably more inertia.
            double aScale = Math.Pow(s, 1.2);
            _joints[0].MaxSpeedRad = 32.0 * DegToRad * s;
            _joints[0].MaxAccelRad = 22.0 * DegToRad * aScale;
            _joints[1].MinRad = j2MinDeg * DegToRad;
            _joints[1].MaxRad = j2MaxDeg * DegToRad;
            _joints[1].MaxSpeedRad = 26.0 * DegToRad * s;
            _joints[1].MaxAccelRad = 18.0 * DegToRad * aScale;
            _joints[2].MinRad = -Math.Abs(j3LimitDeg) * DegToRad;
            _joints[2].MaxRad = Math.Abs(j3LimitDeg) * DegToRad;
            _joints[2].MaxSpeedRad = 30.0 * DegToRad * s;
            _joints[2].MaxAccelRad = 26.0 * DegToRad * aScale;
            _joints[3].MinRad = -Math.Abs(j4LimitDeg) * DegToRad;
            _joints[3].MaxRad = Math.Abs(j4LimitDeg) * DegToRad;
            _joints[3].MaxSpeedRad = 45.0 * DegToRad * s;
            _joints[3].MaxAccelRad = 55.0 * DegToRad * aScale;
            _joints[4].MinRad = -Math.Abs(j5LimitDeg) * DegToRad;
            _joints[4].MaxRad = Math.Abs(j5LimitDeg) * DegToRad;
            _joints[4].MaxSpeedRad = 45.0 * DegToRad * s;
            _joints[4].MaxAccelRad = 55.0 * DegToRad * aScale;
            _joints[5].MaxSpeedRad = 60.0 * DegToRad * s;
            _joints[5].MaxAccelRad = 80.0 * DegToRad * aScale;
        }

        private void RecomputeReachMetrics()
        {
            _shoulderHeight = _joints[0].LocalOffset.y + _joints[1].LocalOffset.y;
            _upperLen = _joints[2].LocalOffset.Magnitude;
            _lowerLen = _joints[3].LocalOffset.Magnitude;
            _wristLen = _joints[4].LocalOffset.Magnitude + _joints[5].LocalOffset.Magnitude + _tipLocalOffset.Magnitude;
            _maxShoulderReach = _upperLen + _lowerLen + _wristLen;
        }

        public JointSpec GetJointSpec(int index) => _joints[index];

        public static double WrapAngleRad(double rad)
        {
            while (rad > Math.PI) rad -= 2.0 * Math.PI;
            while (rad < -Math.PI) rad += 2.0 * Math.PI;
            return rad;
        }

        public static double ShortestDeltaRad(double fromRad, double toRad)
        {
            return WrapAngleRad(toRad - fromRad);
        }

        public double ClampJointRad(int idx, double rad)
        {
            JointSpec spec = _joints[idx];
            if (spec.Continuous) return WrapAngleRad(rad);
            if (rad < spec.MinRad) return spec.MinRad;
            if (rad > spec.MaxRad) return spec.MaxRad;
            return rad;
        }

        /// <summary>
        /// Pure-math Forward Kinematics in armRoot local space. Zero allocations.
        /// Populates internal _jPos and _jAxis arrays for immediate Jacobian construction.
        /// </summary>
        public void ForwardKinematics(double[] qRad, out Vec3d tipPos, out Quatd tipRot)
        {
            Vec3d pos = new Vec3d(0.0, 0.0, 0.0);
            Quatd rot = Quatd.Identity;

            for (int i = 0; i < JointCount; i++)
            {
                JointSpec js = _joints[i];
                pos = pos + rot.Rotate(js.LocalOffset);
                Vec3d axisInRoot = rot.Rotate(js.LocalAxis);
                _jPos[i] = pos;
                _jAxis[i] = axisInRoot;
                rot = (rot * Quatd.AxisAngle(js.LocalAxis, qRad[i])).Normalized();
            }

            tipPos = pos + rot.Rotate(_tipLocalOffset);
            tipRot = (rot * _tipLocalRot).Normalized();
        }

        /// <summary>
        /// Returns the elbow joint position in armRoot local space after ForwardKinematics.
        /// </summary>
        public Vec3d LastElbowPos => _jPos[2];

        /// <summary>
        /// Solves 6-DOF IK for a desired CouplerTip pose in armRoot local space.
        /// Writes solved joint angles (radians) into outAnglesRad. Zero heap allocations.
        /// </summary>
        public ReachStatus SolveIK(
            Vec3d targetPos,
            Quatd targetRot,
            double[] currentAnglesRad,
            bool preferElbowUp,
            bool enforceLandedGroundClearance,
            double[] outAnglesRad,
            out double finalPosErr,
            out double finalAngErrRad)
        {
            // 1. Warm-start from current angles (fastest & smoothest during tracking/dragging).
            double bestCost = RunDlsFromSeed(
                currentAnglesRad, targetPos, targetRot, preferElbowUp, enforceLandedGroundClearance,
                16, _workQ, out double bestPosErr, out double bestAngErr);
            Copy6(_workQ, _bestQ);

            // Check if warm-start already achieved crisp convergence + preferred elbow posture.
            bool needsReseed = bestPosErr > 0.008 || bestAngErr > 0.025;
            if (!needsReseed && preferElbowUp && _workQ[2] < -0.05 && _workQ[1] > 1.25)
            {
                // Elbow is folded underneath; check whether an elbow-up posture is cleaner.
                needsReseed = true;
            }
            double groundElbowMin = _shoulderHeight * 0.65;
            if (!needsReseed && enforceLandedGroundClearance && _jPos[2].y < groundElbowMin)
            {
                needsReseed = true;
            }

            // 2. Deterministic geometric seed fallback (handles large target jumps across the base).
            if (needsReseed)
            {
                // Aim shoulder yaw toward target, accounting for lateral elbow step (+0.40 m).
                double horiz = Math.Sqrt(targetPos.x * targetPos.x + targetPos.z * targetPos.z);
                double baseYaw = horiz > 1e-4 ? Math.Atan2(targetPos.x, targetPos.z) : currentAnglesRad[0];
                double lateralStep = _joints[2].LocalOffset.x;
                if (horiz > Math.Abs(lateralStep) + 0.05)
                {
                    baseYaw -= Math.Asin(Math.Max(-0.95, Math.Min(0.95, lateralStep / horiz)));
                }
                baseYaw = WrapAngleRad(baseYaw);

                // Try up to 4 clean geometric seeds (direct elbow-up/down + wrist-backtrack elbow-up/down).
                for (int s = 0; s < 4; s++)
                {
                    bool tryUp = (s % 2 == 0) ? preferElbowUp : !preferElbowUp;
                    bool backtrackWrist = s >= 2;
                    Vec3d seedTarget = backtrackWrist
                        ? targetPos - targetRot.Rotate(new Vec3d(0.0, _wristLen * 0.90, 0.0))
                        : targetPos;
                    double seedYaw = baseYaw;
                    if (backtrackWrist)
                    {
                        double h2 = Math.Sqrt(seedTarget.x * seedTarget.x + seedTarget.z * seedTarget.z);
                        if (h2 > 1e-4)
                        {
                            seedYaw = Math.Atan2(seedTarget.x, seedTarget.z);
                            if (h2 > Math.Abs(lateralStep) + 0.05)
                            {
                                seedYaw -= Math.Asin(Math.Max(-0.95, Math.Min(0.95, lateralStep / h2)));
                            }
                            seedYaw = WrapAngleRad(seedYaw);
                        }
                    }

                    BuildGeometricSeed(seedYaw, seedTarget, tryUp, _seedQ);

                    double seedCost = RunDlsFromSeed(
                        _seedQ, targetPos, targetRot, preferElbowUp, enforceLandedGroundClearance,
                        28, _workQ, out double sPosErr, out double sAngErr);

                    // Slight hysteresis bonus to warm-start so arm never flips needlessly on tiny moves.
                    if (seedCost + 0.015 < bestCost)
                    {
                        bestCost = seedCost;
                        bestPosErr = sPosErr;
                        bestAngErr = sAngErr;
                        Copy6(_workQ, _bestQ);
                    }
                    if (bestPosErr < 0.002 && bestAngErr < 0.008) break;
                }
            }

            // 3. Wrap continuous joints closest to currentAnglesRad so wrist/turret never spins 360 unnecessarily.
            for (int i = 0; i < JointCount; i++)
            {
                if (_joints[i].Continuous)
                {
                    _bestQ[i] = WrapAngleRad(currentAnglesRad[i] + ShortestDeltaRad(currentAnglesRad[i], _bestQ[i]));
                }
                outAnglesRad[i] = _bestQ[i];
            }

            finalPosErr = bestPosErr;
            finalAngErrRad = bestAngErr;

            // 4. Classify reachability for gizmo/UI feedback.
            if (finalPosErr > 0.035 || finalAngErrRad > 0.12)
            {
                return ReachStatus.OutOfReach;
            }

            // Check margin to joint limits and max radial extension.
            double dx = targetPos.x;
            double dy = targetPos.y - _shoulderHeight;
            double dz = targetPos.z;
            double shoulderDist = Math.Sqrt(dx * dx + dy * dy + dz * dz);
            if (shoulderDist > _maxShoulderReach * 0.93)
            {
                return ReachStatus.NearLimit;
            }

            const double limitMarginRad = 8.0 * DegToRad;
            for (int i = 0; i < JointCount; i++)
            {
                if (_joints[i].Continuous) continue;
                if (_bestQ[i] - _joints[i].MinRad < limitMarginRad || _joints[i].MaxRad - _bestQ[i] < limitMarginRad)
                {
                    return ReachStatus.NearLimit;
                }
            }

            return ReachStatus.Reachable;
        }

        private void BuildGeometricSeed(double yawRad, Vec3d targetPos, bool elbowUp, double[] seedOut)
        {
            double horiz = Math.Sqrt(targetPos.x * targetPos.x + targetPos.z * targetPos.z);
            double dy = targetPos.y - _shoulderHeight;
            double d = Math.Sqrt(horiz * horiz + dy * dy);
            double targetElev = Math.Atan2(horiz, dy); // 0 = straight +Y, +pi/2 = horizontal +Z

            // Estimate 2-link triangle bend for UpperBoom + LowerBoom.
            double effDist = Math.Max(0.45, Math.Min(_upperLen + _lowerLen - 0.15, d - _wristLen * 0.65));
            double cosElbow = (effDist * effDist - _upperLen * _upperLen - _lowerLen * _lowerLen) / (2.0 * _upperLen * _lowerLen);
            cosElbow = Math.Max(-0.98, Math.Min(0.98, cosElbow));
            double elbowBend = Math.Acos(cosElbow);

            double cosAlpha = (effDist * effDist + _upperLen * _upperLen - _lowerLen * _lowerLen) / (2.0 * effDist * _upperLen);
            cosAlpha = Math.Max(-0.98, Math.Min(0.98, cosAlpha));
            double alpha = Math.Acos(cosAlpha);

            seedOut[0] = ClampJointRad(0, yawRad);
            if (elbowUp)
            {
                // Elbow high (+Y): shoulder closer to +Y, elbow bends toward +Z (positive).
                seedOut[1] = ClampJointRad(1, targetElev - alpha);
                seedOut[2] = ClampJointRad(2, +elbowBend);
                seedOut[3] = ClampJointRad(3, -elbowBend * 0.5);
            }
            else
            {
                // Elbow folded back/under: shoulder pitched further out, elbow bends negative.
                seedOut[1] = ClampJointRad(1, targetElev + alpha);
                seedOut[2] = ClampJointRad(2, -elbowBend);
                seedOut[3] = ClampJointRad(3, +elbowBend * 0.5);
            }
            seedOut[4] = 0.0;
            seedOut[5] = 0.0;
        }

        private double RunDlsFromSeed(
            double[] seedRad,
            Vec3d targetPos,
            Quatd targetRot,
            bool preferElbowUp,
            bool enforceLandedGroundClearance,
            int maxIterations,
            double[] qOut,
            out double posErrMag,
            out double angErrMag)
        {
            Copy6(seedRad, qOut);
            posErrMag = 999.0;
            angErrMag = 999.0;

            const double rotWeight = 0.65; // Balances meters vs radians cleanly in 6D task space.

            for (int iter = 0; iter < maxIterations; iter++)
            {
                ForwardKinematics(qOut, out Vec3d tipPos, out Quatd tipRot);

                Vec3d pErr = targetPos - tipPos;
                Vec3d rErr = Quatd.RotationError(tipRot, targetRot);

                posErrMag = pErr.Magnitude;
                angErrMag = rErr.Magnitude;

                if (posErrMag < 0.0005 && angErrMag < 0.002)
                {
                    break;
                }

                // Clamp per-step task error so large jumps (up to 12m arms) take smooth, stable Newton steps.
                double maxPosStep = Math.Max(0.45, _maxShoulderReach * 0.12);
                double pScale = posErrMag > maxPosStep ? (maxPosStep / posErrMag) : 1.0;
                double rScale = angErrMag > 0.55 ? (0.55 / angErrMag) : 1.0;

                _err[0] = pErr.x * pScale;
                _err[1] = pErr.y * pScale;
                _err[2] = pErr.z * pScale;
                _err[3] = rErr.x * rScale * rotWeight;
                _err[4] = rErr.y * rScale * rotWeight;
                _err[5] = rErr.z * rScale * rotWeight;

                // Build 6x6 Jacobian J (columns = joints 0..5).
                for (int j = 0; j < JointCount; j++)
                {
                    Vec3d r = tipPos - _jPos[j];
                    Vec3d lin = Vec3d.Cross(_jAxis[j], r);
                    Vec3d ang = _jAxis[j];

                    _J[0 * 6 + j] = lin.x;
                    _J[1 * 6 + j] = lin.y;
                    _J[2 * 6 + j] = lin.z;
                    _J[3 * 6 + j] = ang.x * rotWeight;
                    _J[4 * 6 + j] = ang.y * rotWeight;
                    _J[5 * 6 + j] = ang.z * rotWeight;
                }

                // Adaptive Levenberg-Marquardt damping prevents wild spins near singularities.
                double errNorm = posErrMag + 0.5 * angErrMag;
                double lambda = 0.035 + 0.12 * Math.Min(1.0, errNorm);
                double lambdaSq = lambda * lambda;

                // Compute symmetric 6x6 A = J * J^T + lambda^2 * I.
                for (int r = 0; r < 6; r++)
                {
                    int rOff = r * 6;
                    for (int c = 0; c <= r; c++)
                    {
                        int cOff = c * 6;
                        double sum = 0.0;
                        for (int k = 0; k < 6; k++)
                        {
                            sum += _J[rOff + k] * _J[cOff + k];
                        }
                        if (r == c) sum += lambdaSq;
                        _A[rOff + c] = sum;
                        _A[cOff + r] = sum;
                    }
                }

                if (!SolveCholesky6x6(_A, _err, _L, _y, _z))
                {
                    break;
                }

                // dq = J^T * z
                double maxStep = 0.0;
                for (int j = 0; j < 6; j++)
                {
                    double sum = 0.0;
                    for (int r = 0; r < 6; r++)
                    {
                        sum += _J[r * 6 + j] * _z[r];
                    }
                    _dq[j] = sum;
                    double absSum = Math.Abs(sum);
                    if (absSum > maxStep) maxStep = absSum;
                }

                // Cap per-iteration joint step at 0.35 rad (~20 deg) for guaranteed stability.
                double stepScale = maxStep > 0.35 ? (0.35 / maxStep) : 1.0;
                for (int j = 0; j < 6; j++)
                {
                    qOut[j] = ClampJointRad(j, qOut[j] + _dq[j] * stepScale);
                }
            }

            // Final exact residual evaluation.
            ForwardKinematics(qOut, out Vec3d finalPos, out Quatd finalRot);
            posErrMag = (targetPos - finalPos).Magnitude;
            angErrMag = Quatd.RotationError(finalRot, targetRot).Magnitude;

            // Posture score (lower is better): task error + small elbow/clearance preference.
            double cost = posErrMag * 4.0 + angErrMag * 0.8;
            double elbowY = _jPos[2].y;
            double groundClearY = _shoulderHeight * 0.60;
            if (enforceLandedGroundClearance && elbowY < groundClearY)
            {
                cost += (groundClearY - elbowY) * 2.5;
            }
            double maxClampedY = Math.Max(3.5, _maxShoulderReach * 0.65);
            if (preferElbowUp)
            {
                // Prefer higher elbow (+Y) when landed or elbow-up selected.
                cost -= Math.Max(-0.5, Math.Min(maxClampedY, elbowY)) * 0.025;
            }
            else
            {
                cost += Math.Max(-0.5, Math.Min(maxClampedY, elbowY)) * 0.015;
            }

            return cost;
        }

        /// <summary>
        /// Solves SPD linear system A * x = b for 6x6 matrices with zero allocations.
        /// </summary>
        private static bool SolveCholesky6x6(double[] A, double[] b, double[] L, double[] y, double[] x)
        {
            for (int i = 0; i < 6; i++)
            {
                int iOff = i * 6;
                for (int j = 0; j <= i; j++)
                {
                    int jOff = j * 6;
                    double sum = A[iOff + j];
                    for (int k = 0; k < j; k++)
                    {
                        sum -= L[iOff + k] * L[jOff + k];
                    }

                    if (i == j)
                    {
                        if (sum <= 1e-12) return false;
                        L[iOff + j] = Math.Sqrt(sum);
                    }
                    else
                    {
                        L[iOff + j] = sum / L[jOff + j];
                    }
                }
            }

            // Forward substitution: L * y = b
            for (int i = 0; i < 6; i++)
            {
                int iOff = i * 6;
                double sum = b[i];
                for (int k = 0; k < i; k++)
                {
                    sum -= L[iOff + k] * y[k];
                }
                y[i] = sum / L[iOff + i];
            }

            // Back substitution: L^T * x = y
            for (int i = 5; i >= 0; i--)
            {
                double sum = y[i];
                for (int k = i + 1; k < 6; k++)
                {
                    sum -= L[k * 6 + i] * x[k];
                }
                x[i] = sum / L[i * 6 + i];
            }

            return true;
        }

        /// <summary>
        /// Quintic minimum-jerk S-curve (zero velocity and zero acceleration at both u=0 and u=1).
        /// </summary>
        public static double MinimumJerk(double u)
        {
            if (u <= 0.0) return 0.0;
            if (u >= 1.0) return 1.0;
            double u2 = u * u;
            return u2 * u * (10.0 + u * (-15.0 + 6.0 * u));
        }

        /// <summary>
        /// Derivative of quintic minimum-jerk curve (peak 1.875 at u=0.5).
        /// </summary>
        public static double MinimumJerkDeriv(double u)
        {
            if (u <= 0.0 || u >= 1.0) return 0.0;
            double omt = 1.0 - u;
            return 30.0 * u * u * omt * omt;
        }

        /// <summary>
        /// Computes realistic synchronized minimum-jerk duration for a multi-joint preset transition.
        /// </summary>
        public double ComputePresetDuration(double[] startRad, double[] endRad, double speedScale)
        {
            const double minJerkPeakFactor = 1.875;
            double longest = 1.15;
            for (int i = 0; i < JointCount; i++)
            {
                JointSpec js = _joints[i];
                double delta = js.Continuous
                    ? Math.Abs(ShortestDeltaRad(startRad[i], endRad[i]))
                    : Math.Abs(endRad[i] - startRad[i]);
                if (delta < 1e-4) continue;

                double maxV = js.MaxSpeedRad * speedScale;
                double maxA = js.MaxAccelRad * speedScale;
                // Bound by both peak speed (1.875 * d / T <= maxV) and peak accel (5.7735 * d / T^2 <= maxA).
                double tVel = (delta * minJerkPeakFactor) / Math.Max(0.05, maxV);
                double tAcc = Math.Sqrt((delta * 5.7735) / Math.Max(0.05, maxA));
                double t = Math.Max(tVel, tAcc);
                if (t > longest) longest = t;
            }
            return longest;
        }

        /// <summary>
        /// Acceleration- and braking-limited second-order joint integrator giving genuine mechanical weight,
        /// smooth inertia ramp-up, and soft critically-damped arrival cushion with zero allocation.
        /// Returns true if any joint is still moving or settling.
        /// </summary>
        public bool StepJointsWeighted(
            double[] currentAnglesRad,
            double[] jointVelRad,
            double[] targetAnglesRad,
            double dt,
            double speedScale,
            double accelScale)
        {
            bool moving = false;
            const double settleZoneRad = 0.045; // ~2.6 deg soft final cushion

            for (int i = 0; i < JointCount; i++)
            {
                JointSpec js = _joints[i];
                double err = js.Continuous
                    ? ShortestDeltaRad(currentAnglesRad[i], targetAnglesRad[i])
                    : (targetAnglesRad[i] - currentAnglesRad[i]);
                double absErr = Math.Abs(err);
                double v = jointVelRad[i];

                if (absErr < 4.0e-4 && Math.Abs(v) < 2.0e-3)
                {
                    if (absErr > 0.0) currentAnglesRad[i] = ClampJointRad(i, targetAnglesRad[i]);
                    jointVelRad[i] = 0.0;
                    continue;
                }

                double maxV = js.MaxSpeedRad * speedScale;
                double maxA = js.MaxAccelRad * accelScale;
                // Deliberate parabolic braking (0.72 * maxA) gives genuine mechanical mass & smooth ease-out.
                double brakeA = maxA * 0.72;

                double vBrake = Math.Sqrt(2.0 * brakeA * absErr);
                double vDesMag = Math.Min(maxV, vBrake);
                if (absErr < settleZoneRad)
                {
                    double frac = absErr / settleZoneRad;
                    // Smooth finite-time settle cushion without a lingering asymptotic tail.
                    double softV = Math.Sqrt(2.0 * brakeA * settleZoneRad) * (0.18 * Math.Sqrt(frac) + 0.82 * frac);
                    if (softV < vDesMag) vDesMag = softV;
                }

                double vDesired = Math.Sign(err) * vDesMag;

                // Ramp velocity smoothly with real joint inertia (never instantaneous jumps!).
                double dv = vDesired - v;
                double maxDv = maxA * dt;
                if (Math.Abs(dv) <= maxDv) v = vDesired;
                else v += Math.Sign(dv) * maxDv;

                double nextAngle = currentAnglesRad[i] + v * dt;

                // Snap cleanly on final micro-step so it never chatters or lingers.
                if (absErr < 0.004 && Math.Sign(v) == Math.Sign(err) && Math.Abs(v * dt) >= absErr)
                {
                    nextAngle = targetAnglesRad[i];
                    v = 0.0;
                }

                double clamped = ClampJointRad(i, nextAngle);
                if (!js.Continuous && Math.Abs(clamped - nextAngle) > 1e-6)
                {
                    v = 0.0;
                }

                currentAnglesRad[i] = clamped;
                jointVelRad[i] = v;
                moving = true;
            }
            return moving;
        }

        /// <summary>
        /// Legacy constant-rate stepper retained for compatibility.
        /// </summary>
        public bool StepJointsToward(double[] currentAnglesRad, double[] targetAnglesRad, double dt, double speedScale)
        {
            bool moved = false;
            for (int i = 0; i < JointCount; i++)
            {
                JointSpec js = _joints[i];
                double delta = js.Continuous
                    ? ShortestDeltaRad(currentAnglesRad[i], targetAnglesRad[i])
                    : (targetAnglesRad[i] - currentAnglesRad[i]);

                if (Math.Abs(delta) < 1e-5)
                {
                    continue;
                }

                double maxStep = js.MaxSpeedRad * speedScale * dt;
                if (Math.Abs(delta) <= maxStep)
                {
                    currentAnglesRad[i] = ClampJointRad(i, targetAnglesRad[i]);
                }
                else
                {
                    currentAnglesRad[i] = ClampJointRad(i, currentAnglesRad[i] + Math.Sign(delta) * maxStep);
                }
                moved = true;
            }
            return moved;
        }

        /// <summary>
        /// Computes finite-difference Jacobian verification error for automated tests.
        /// </summary>
        public double VerifyAnalyticalJacobian(double[] qRad)
        {
            ForwardKinematics(qRad, out Vec3d tip0, out Quatd rot0);
            double[] qPert = new double[JointCount];
            const double eps = 1e-6;
            double maxErr = 0.0;

            for (int j = 0; j < JointCount; j++)
            {
                Vec3d r = tip0 - _jPos[j];
                Vec3d linAnalytic = Vec3d.Cross(_jAxis[j], r);
                Vec3d angAnalytic = _jAxis[j];

                Copy6(qRad, qPert);
                qPert[j] += eps;
                ForwardKinematics(qPert, out Vec3d tip1, out Quatd rot1);

                Vec3d linFd = (tip1 - tip0) * (1.0 / eps);
                Vec3d angFd = Quatd.RotationError(rot0, rot1) * (1.0 / eps);

                double e1 = (linAnalytic - linFd).Magnitude;
                double e2 = (angAnalytic - angFd).Magnitude;
                if (e1 > maxErr) maxErr = e1;
                if (e2 > maxErr) maxErr = e2;
            }
            return maxErr;
        }

        public static void DegreesToRadians(double[] deg, double[] radOut)
        {
            for (int i = 0; i < JointCount; i++) radOut[i] = deg[i] * DegToRad;
        }

        public static void RadiansToDegrees(double[] rad, double[] degOut)
        {
            for (int i = 0; i < JointCount; i++) degOut[i] = rad[i] * RadToDeg;
        }

        private static void Copy6(double[] src, double[] dst)
        {
            dst[0] = src[0];
            dst[1] = src[1];
            dst[2] = src[2];
            dst[3] = src[3];
            dst[4] = src[4];
            dst[5] = src[5];
        }
    }
}
