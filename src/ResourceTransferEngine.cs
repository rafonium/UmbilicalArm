using System;
using System.Collections.Generic;
using UnityEngine;

namespace UmbilicalArm
{
    public enum TransferDirection : sbyte
    {
        PullToArm = -1,
        Stopped = 0,
        PushToTarget = 1
    }

    /// <summary>
    /// Preallocated, zero-GC cross-vessel propellant/resource transfer engine.
    /// Caches PartResource lists on connect and refreshes only on vessel modification events.
    /// Automatically supports all stock + modded transferable resources (LF, Ox, Mono, EC, LH2, LCH4, Ore, etc.).
    /// </summary>
    public sealed class ResourceTransferEngine
    {
        public sealed class Channel
        {
            public int ResourceId;
            public string Name;
            public string ShortName;
            public readonly List<PartResource> ArmResources = new List<PartResource>(16);
            public readonly List<PartResource> TargetResources = new List<PartResource>(16);
            public double ArmAmount;
            public double ArmMax;
            public double TargetAmount;
            public double TargetMax;
            public TransferDirection Direction;
            public bool BalanceMode;

            // Quantized cached UI labels -> zero string allocation in steady OnGUI frames.
            private int _lastArmPct = -1;
            private int _lastTgtPct = -1;
            public string CachedArmPctStr = "0%";
            public string CachedTgtPctStr = "0%";

            public void UpdateCachedLabels()
            {
                int aPct = ArmMax > 1e-6 ? (int)Math.Round(100.0 * ArmAmount / ArmMax) : 0;
                int tPct = TargetMax > 1e-6 ? (int)Math.Round(100.0 * TargetAmount / TargetMax) : 0;
                if (aPct < 0) aPct = 0; else if (aPct > 100) aPct = 100;
                if (tPct < 0) tPct = 0; else if (tPct > 100) tPct = 100;

                if (aPct != _lastArmPct)
                {
                    _lastArmPct = aPct;
                    CachedArmPctStr = aPct + "%";
                }
                if (tPct != _lastTgtPct)
                {
                    _lastTgtPct = tPct;
                    CachedTgtPctStr = tPct + "%";
                }
            }
        }

        private readonly List<Channel> _channels = new List<Channel>(12);
        private readonly Dictionary<int, Channel> _channelLookup = new Dictionary<int, Channel>(16);
        private readonly List<PartResource> _armEcCache = new List<PartResource>(8);

        private Vessel _armVessel;
        private Vessel _targetVessel;
        private bool _isActive;
        private int _ecResourceId = -1;

        public int ChannelCount => _channels.Count;
        public Channel GetChannel(int idx) => _channels[idx];
        public bool HasActiveTransfer => _isActive;
        public bool IsLowPower { get; private set; }

        public void Bind(Vessel armVessel, Vessel targetVessel)
        {
            _armVessel = armVessel;
            _targetVessel = targetVessel;
            RebuildCache();
        }

        public void Clear()
        {
            _armVessel = null;
            _targetVessel = null;
            _channels.Clear();
            _channelLookup.Clear();
            _armEcCache.Clear();
            _isActive = false;
            IsLowPower = false;
        }

        /// <summary>
        /// Scans both vessels once to find all shared transferable resources.
        /// Called only on connect or vessel modification event.
        /// </summary>
        public void RebuildCache()
        {
            _channels.Clear();
            _channelLookup.Clear();
            _armEcCache.Clear();
            _isActive = false;
            IsLowPower = false;

            if (_armVessel == null || _targetVessel == null) return;

            if (_ecResourceId == -1)
            {
                PartResourceDefinition ecDef = PartResourceLibrary.Instance != null
                    ? PartResourceLibrary.Instance.GetDefinition("ElectricCharge")
                    : null;
                if (ecDef != null) _ecResourceId = ecDef.id;
            }

            // 1. Collect all transferable resources on arm vessel.
            List<Part> armParts = _armVessel.parts;
            for (int i = 0; i < armParts.Count; i++)
            {
                Part p = armParts[i];
                if (p == null) continue;
                PartResourceList rList = p.Resources;
                int rCount = rList.Count;
                for (int r = 0; r < rCount; r++)
                {
                    PartResource pr = rList[r];
                    if (!IsTransferable(pr)) continue;
                    if (pr.info.id == _ecResourceId) _armEcCache.Add(pr);

                    if (!_channelLookup.TryGetValue(pr.info.id, out Channel ch))
                    {
                        ch = new Channel
                        {
                            ResourceId = pr.info.id,
                            Name = pr.info.displayName ?? pr.resourceName,
                            ShortName = AbbreviateName(pr.resourceName)
                        };
                        _channelLookup.Add(pr.info.id, ch);
                    }
                    ch.ArmResources.Add(pr);
                }
            }

            // 2. Match against target vessel resources.
            List<Part> tgtParts = _targetVessel.parts;
            for (int i = 0; i < tgtParts.Count; i++)
            {
                Part p = tgtParts[i];
                if (p == null) continue;
                PartResourceList rList = p.Resources;
                int rCount = rList.Count;
                for (int r = 0; r < rCount; r++)
                {
                    PartResource pr = rList[r];
                    if (!IsTransferable(pr)) continue;
                    if (_channelLookup.TryGetValue(pr.info.id, out Channel ch))
                    {
                        ch.TargetResources.Add(pr);
                    }
                }
            }

            // 3. Keep only resources with capacity on BOTH sides.
            foreach (KeyValuePair<int, Channel> kvp in _channelLookup)
            {
                Channel ch = kvp.Value;
                if (ch.ArmResources.Count > 0 && ch.TargetResources.Count > 0)
                {
                    _channels.Add(ch);
                }
            }

            RefreshTotals();
        }

        private static bool IsTransferable(PartResource pr)
        {
            if (pr == null || pr.info == null) return false;
            if (pr.maxAmount <= 1e-6) return false;
            if (pr.info.resourceTransferMode == ResourceTransferMode.NONE) return false;
            if (pr.info.resourceFlowMode == ResourceFlowMode.NO_FLOW) return false;
            return true;
        }

        private static string AbbreviateName(string raw)
        {
            if (string.IsNullOrEmpty(raw)) return "RES";
            switch (raw)
            {
                case "LiquidFuel": return "Liquid Fuel";
                case "Oxidizer": return "Oxidizer";
                case "MonoPropellant": return "MonoProp";
                case "ElectricCharge": return "Electric";
                case "LqdHydrogen": return "Lqd Hydrogen";
                case "LqdMethane": return "Lqd Methane";
                case "LqdOxygen": return "Lqd Oxygen";
                case "XenonGas": return "Xenon";
                default: return raw;
            }
        }

        public void RefreshTotals()
        {
            for (int i = 0; i < _channels.Count; i++)
            {
                Channel ch = _channels[i];
                double aAmt = 0.0, aMax = 0.0;
                for (int k = 0; k < ch.ArmResources.Count; k++)
                {
                    PartResource pr = ch.ArmResources[k];
                    if (pr == null || !pr.flowState) continue;
                    aAmt += pr.amount;
                    aMax += pr.maxAmount;
                }

                double tAmt = 0.0, tMax = 0.0;
                for (int k = 0; k < ch.TargetResources.Count; k++)
                {
                    PartResource pr = ch.TargetResources[k];
                    if (pr == null || !pr.flowState) continue;
                    tAmt += pr.amount;
                    tMax += pr.maxAmount;
                }

                ch.ArmAmount = aAmt;
                ch.ArmMax = aMax;
                ch.TargetAmount = tAmt;
                ch.TargetMax = tMax;
                ch.UpdateCachedLabels();
            }
        }

        public void SetAllFillTarget()
        {
            for (int i = 0; i < _channels.Count; i++)
            {
                Channel ch = _channels[i];
                ch.BalanceMode = false;
                // Don't drain arm's own EC automatically unless user explicitly clicks EC push.
                ch.Direction = (ch.ResourceId == _ecResourceId)
                    ? TransferDirection.Stopped
                    : TransferDirection.PushToTarget;
            }
            RecalcActiveFlag();
        }

        public void SetAllDrainTarget()
        {
            for (int i = 0; i < _channels.Count; i++)
            {
                Channel ch = _channels[i];
                ch.BalanceMode = false;
                ch.Direction = (ch.ResourceId == _ecResourceId)
                    ? TransferDirection.Stopped
                    : TransferDirection.PullToArm;
            }
            RecalcActiveFlag();
        }

        public void SetAllBalance()
        {
            for (int i = 0; i < _channels.Count; i++)
            {
                Channel ch = _channels[i];
                ch.BalanceMode = true;
                ch.Direction = TransferDirection.Stopped;
            }
            RecalcActiveFlag();
        }

        public void StopAll()
        {
            for (int i = 0; i < _channels.Count; i++)
            {
                _channels[i].Direction = TransferDirection.Stopped;
                _channels[i].BalanceMode = false;
            }
            _isActive = false;
            IsLowPower = false;
        }

        public void SetChannelDirection(int idx, TransferDirection dir)
        {
            if (idx < 0 || idx >= _channels.Count) return;
            _channels[idx].BalanceMode = false;
            _channels[idx].Direction = dir;
            RecalcActiveFlag();
        }

        private void RecalcActiveFlag()
        {
            _isActive = false;
            for (int i = 0; i < _channels.Count; i++)
            {
                if (_channels[i].Direction != TransferDirection.Stopped || _channels[i].BalanceMode)
                {
                    _isActive = true;
                    return;
                }
            }
        }

        /// <summary>
        /// Executes one zero-allocation FixedUpdate transfer step.
        /// Scales naturally for both small probes and huge RSS/CryoTanks vessels.
        /// </summary>
        public void Step(double dt, double baseUnitsPerSec, double basePercentPerSec, double speedMult, double pumpEcPerSec)
        {
            if (!_isActive || _armVessel == null || _targetVessel == null) return;

            bool needsPumpEc = false;
            for (int i = 0; i < _channels.Count; i++)
            {
                Channel ch = _channels[i];
                if ((ch.Direction != TransferDirection.Stopped || ch.BalanceMode) && ch.ResourceId != _ecResourceId)
                {
                    needsPumpEc = true;
                    break;
                }
            }

            if (needsPumpEc && pumpEcPerSec > 0.0)
            {
                double ecRequired = pumpEcPerSec * speedMult * dt;
                double drawn = DrainFromList(_armEcCache, ecRequired);
                if (drawn < ecRequired * 0.25)
                {
                    IsLowPower = true;
                    return;
                }
            }
            IsLowPower = false;

            bool anyRemaining = false;

            for (int i = 0; i < _channels.Count; i++)
            {
                Channel ch = _channels[i];
                if (ch.Direction == TransferDirection.Stopped && !ch.BalanceMode) continue;

                // Recompute live unlocked totals for this active channel.
                double aAmt = 0.0, aMax = 0.0;
                for (int k = 0; k < ch.ArmResources.Count; k++)
                {
                    PartResource pr = ch.ArmResources[k];
                    if (pr == null || !pr.flowState) continue;
                    aAmt += pr.amount;
                    aMax += pr.maxAmount;
                }

                double tAmt = 0.0, tMax = 0.0;
                for (int k = 0; k < ch.TargetResources.Count; k++)
                {
                    PartResource pr = ch.TargetResources[k];
                    if (pr == null || !pr.flowState) continue;
                    tAmt += pr.amount;
                    tMax += pr.maxAmount;
                }

                ch.ArmAmount = aAmt;
                ch.ArmMax = aMax;
                ch.TargetAmount = tAmt;
                ch.TargetMax = tMax;

                double refCap = Math.Max(aMax, tMax);
                double ratePerSec = Math.Max(baseUnitsPerSec, refCap * basePercentPerSec) * speedMult;
                double maxDelta = ratePerSec * dt;

                double moved = 0.0;
                if (ch.BalanceMode)
                {
                    double totalMax = aMax + tMax;
                    if (totalMax > 1e-6)
                    {
                        double targetRatio = (aAmt + tAmt) / totalMax;
                        double desiredTgt = targetRatio * tMax;
                        double diff = desiredTgt - tAmt;
                        if (Math.Abs(diff) <= 1e-4)
                        {
                            ch.BalanceMode = false;
                        }
                        else if (diff > 0.0)
                        {
                            moved = TransferBetween(ch.ArmResources, ch.TargetResources, Math.Min(diff, maxDelta));
                            if (moved <= 1e-7) ch.BalanceMode = false;
                        }
                        else
                        {
                            moved = TransferBetween(ch.TargetResources, ch.ArmResources, Math.Min(-diff, maxDelta));
                            if (moved <= 1e-7) ch.BalanceMode = false;
                        }
                    }
                    else
                    {
                        ch.BalanceMode = false;
                    }
                }
                else if (ch.Direction == TransferDirection.PushToTarget)
                {
                    moved = TransferBetween(ch.ArmResources, ch.TargetResources, maxDelta);
                    if (moved <= 1e-7) ch.Direction = TransferDirection.Stopped;
                }
                else if (ch.Direction == TransferDirection.PullToArm)
                {
                    moved = TransferBetween(ch.TargetResources, ch.ArmResources, maxDelta);
                    if (moved <= 1e-7) ch.Direction = TransferDirection.Stopped;
                }

                if (ch.Direction != TransferDirection.Stopped || ch.BalanceMode)
                {
                    anyRemaining = true;
                }

                // Update amounts for display.
                if (moved > 0.0)
                {
                    aAmt = 0.0; tAmt = 0.0;
                    for (int k = 0; k < ch.ArmResources.Count; k++)
                    {
                        PartResource pr = ch.ArmResources[k];
                        if (pr != null && pr.flowState) aAmt += pr.amount;
                    }
                    for (int k = 0; k < ch.TargetResources.Count; k++)
                    {
                        PartResource pr = ch.TargetResources[k];
                        if (pr != null && pr.flowState) tAmt += pr.amount;
                    }
                    ch.ArmAmount = aAmt;
                    ch.TargetAmount = tAmt;
                }

                ch.UpdateCachedLabels();
            }

            _isActive = anyRemaining;
        }

        private static double TransferBetween(List<PartResource> src, List<PartResource> dst, double requested)
        {
            if (requested <= 1e-9) return 0.0;

            double avail = 0.0;
            for (int i = 0; i < src.Count; i++)
            {
                PartResource pr = src[i];
                if (pr != null && pr.flowState && pr.amount > 0.0) avail += pr.amount;
            }
            if (avail <= 1e-9) return 0.0;

            double space = 0.0;
            for (int i = 0; i < dst.Count; i++)
            {
                PartResource pr = dst[i];
                if (pr != null && pr.flowState)
                {
                    double s = pr.maxAmount - pr.amount;
                    if (s > 0.0) space += s;
                }
            }
            if (space <= 1e-9) return 0.0;

            double toMove = Math.Min(requested, Math.Min(avail, space));
            if (toMove <= 1e-9) return 0.0;

            // Proportional drain & fill keeps vessel CoM balanced across symmetric tanks!
            double drainRatio = toMove / avail;
            double actuallyDrained = 0.0;
            for (int i = 0; i < src.Count; i++)
            {
                PartResource pr = src[i];
                if (pr == null || !pr.flowState || pr.amount <= 0.0) continue;
                double d = pr.amount * drainRatio;
                if (d > pr.amount) d = pr.amount;
                pr.amount -= d;
                if (pr.amount < 0.0) pr.amount = 0.0;
                actuallyDrained += d;
            }

            double fillRatio = actuallyDrained / space;
            for (int i = 0; i < dst.Count; i++)
            {
                PartResource pr = dst[i];
                if (pr == null || !pr.flowState) continue;
                double s = pr.maxAmount - pr.amount;
                if (s <= 0.0) continue;
                double add = s * fillRatio;
                if (add > s) add = s;
                pr.amount += add;
                if (pr.amount > pr.maxAmount) pr.amount = pr.maxAmount;
            }

            return actuallyDrained;
        }

        private static double DrainFromList(List<PartResource> list, double requested)
        {
            double avail = 0.0;
            for (int i = 0; i < list.Count; i++)
            {
                PartResource pr = list[i];
                if (pr != null && pr.flowState && pr.amount > 0.0) avail += pr.amount;
            }
            if (avail <= 1e-9) return 0.0;

            double toDrain = Math.Min(requested, avail);
            double ratio = toDrain / avail;
            for (int i = 0; i < list.Count; i++)
            {
                PartResource pr = list[i];
                if (pr == null || !pr.flowState || pr.amount <= 0.0) continue;
                double d = pr.amount * ratio;
                pr.amount = Math.Max(0.0, pr.amount - d);
            }
            return toDrain;
        }
    }
}
