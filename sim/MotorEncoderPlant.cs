// =============================================================================
// Virtual DC Motor + STM32 TIM1 Quadrature Encoder Plant for Renode
//
// Emulates STM32F446 TIM1 (0x40010000) in 4x Quadrature Encoder Mode (96 CPR =
// 384 edges/rev), coupled to MOTOR_ONE's physical driver outputs:
//   - TIM9 ARR (0x4001402C) & CCR1 (0x40014034) -> 40 kHz Vref PWM duty
//   - GPIOC ODR (0x40020814, bit 12)            -> INA
//   - GPIOA ODR (0x40020014, bit 11)            -> INB
//
// Exposes two separate NVIC lines matching RM0390:
//   - UpdateIRQ -> nvic@25 (TIM1_UP_TIM10_IRQn)
//   - CcIRQ     -> nvic@27 (TIM1_CC_IRQn)
// =============================================================================

using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Peripherals.Bus;

namespace Antmicro.Renode.Peripherals.Timers
{
    public class MotorEncoderPlant : IDoubleWordPeripheral, IKnownSize
    {
        public MotorEncoderPlant(IMachine machine)
        {
            this.machine = machine;
            this.sysbus  = machine.SystemBus;

            this.UpdateIRQ = new GPIO();
            this.CcIRQ     = new GPIO();

            this.physicsThread = machine.ObtainManagedThread(StepPhysics, PhysicsHz);
            this.physicsThread.Start();

            Reset();
        }

        public GPIO UpdateIRQ { get; private set; }
        public GPIO CcIRQ { get; private set; }

        public long Size => 0x400;

        public void Reset()
        {
            lock (sync)
            {
                cr1 = 0;
                cr2 = 0;
                smcr = 0;
                dier = 0;
                sr = 0;
                ccmr1 = 0;
                ccmr2 = 0;
                ccer = 0;
                cnt = 0;
                psc = 0;
                arr = 0xFFFF;
                rcr = 0;
                ccr1 = 0;
                ccr2 = 0;
                ccr3 = 0;
                ccr4 = 0;
                bdtr = 0;

                omegaRadPerSec = 0.0;
                angleRad = 0.0;
                edgeAccum = 0.0;
                totalEdges = 0;
                stallMotor = false;

                UpdateInterruptLines();
            }
        }

        public uint ReadDoubleWord(long offset)
        {
            lock (sync)
            {
                switch (offset)
                {
                    case 0x00: return cr1;
                    case 0x04: return cr2;
                    case 0x08: return smcr;
                    case 0x0C: return dier;
                    case 0x10: return sr;
                    case 0x14: return 0;
                    case 0x18: return ccmr1;
                    case 0x1C: return ccmr2;
                    case 0x20: return ccer;
                    case 0x24: return cnt;
                    case 0x28: return psc;
                    case 0x2C: return arr;
                    case 0x30: return rcr;
                    case 0x34: return ccr1;
                    case 0x38: return ccr2;
                    case 0x3C: return ccr3;
                    case 0x40: return ccr4;
                    case 0x44: return bdtr;
                    default:   return 0;
                }
            }
        }

        public void WriteDoubleWord(long offset, uint value)
        {
            lock (sync)
            {
                switch (offset)
                {
                    case 0x00: cr1 = value; break;
                    case 0x04: cr2 = value; break;
                    case 0x08: smcr = value; break;
                    case 0x0C:
                        dier = value;
                        UpdateInterruptLines();
                        break;
                    case 0x10:
                        sr &= value; // STM32 rc_w0: write 0 to clear flags
                        UpdateInterruptLines();
                        break;
                    case 0x14:
                        if ((value & 0x01) != 0)
                        {
                            cnt = ((cr1 & 0x10) != 0) ? arr : 0U;
                        }
                        break;
                    case 0x18: ccmr1 = value; break;
                    case 0x1C: ccmr2 = value; break;
                    case 0x20: ccer = value; break;
                    case 0x24: cnt = value & 0xFFFFU; break;
                    case 0x28: psc = value & 0xFFFFU; break;
                    case 0x2C: arr = value & 0xFFFFU; break;
                    case 0x30: rcr = value & 0xFFU; break;
                    case 0x34: ccr1 = value & 0xFFFFU; break;
                    case 0x38: ccr2 = value & 0xFFFFU; break;
                    case 0x3C: ccr3 = value & 0xFFFFU; break;
                    case 0x40: ccr4 = value & 0xFFFFU; break;
                    case 0x44: bdtr = value; break;
                    default: break;
                }
            }
        }

        public bool StallMotor
        {
            get { return stallMotor; }
            set { stallMotor = value; }
        }

        public double OmegaRadPerSec => omegaRadPerSec;
        public double AngleRad => angleRad;
        public long TotalEdges => totalEdges;

        private void UpdateInterruptLines()
        {
            bool upPending = ((sr & 0x01U) != 0) && ((dier & 0x01U) != 0);
            bool ccPending = ((sr & 0x08U) != 0) && ((dier & 0x08U) != 0);
            UpdateIRQ.Set(upPending);
            CcIRQ.Set(ccPending);
        }

        private void StepEncoderEdge(int step)
        {
            if (step > 0)
            {
                cr1 &= ~0x10U; // DIR = 0 (up)
                if (cnt >= arr)
                {
                    cnt = 0;
                    sr |= 0x01U; // UIF
                }
                else
                {
                    cnt++;
                }
            }
            else
            {
                cr1 |= 0x10U; // DIR = 1 (down)
                if (cnt == 0)
                {
                    cnt = arr;
                    sr |= 0x01U; // UIF
                }
                else
                {
                    cnt--;
                }
            }

            if (cnt == ccr3)
            {
                sr |= 0x08U; // CC3IF
            }

            totalEdges += step;
        }

        private void StepPhysics()
        {
            uint t9Arr  = sysbus.ReadDoubleWord(Tim9ArrAddr);
            uint t9Ccr1 = sysbus.ReadDoubleWord(Tim9Ccr1Addr);
            uint odrC   = sysbus.ReadDoubleWord(GpioCOdrAddr);
            uint odrA   = sysbus.ReadDoubleWord(GpioAOdrAddr);

            bool ina = (odrC & (1U << 12)) != 0;
            bool inb = (odrA & (1U << 11)) != 0;

            double duty = (t9Arr > 0) ? ((double)t9Ccr1 / (double)(t9Arr + 1U)) : 0.0;
            if (duty > 1.0)
            {
                duty = 1.0;
            }

            double driveSign = 0.0;
            double damping   = 4.0;

            if (ina && !inb)
            {
                driveSign = 1.0;
            }
            else if (!ina && inb)
            {
                driveSign = -1.0;
            }
            else if (ina && inb)
            {
                damping = 30.0; // Short-brake electromagnetic damping
            }

            double effort = (duty > 0.05) ? ((duty - 0.05) / 0.95) : 0.0;
            double dt     = 1.0 / PhysicsHz;

            lock (sync)
            {
                if (stallMotor)
                {
                    omegaRadPerSec = 0.0;
                    return;
                }

                // 24V DC motor rotor dynamics: max ~40 rad/s at effort=1.0
                double accel = (160.0 * driveSign * effort) - (damping * omegaRadPerSec);
                omegaRadPerSec += accel * dt;

                // Static friction deadzone at very low residual speed
                if ((effort == 0.0) && (Math.Abs(omegaRadPerSec) < 0.08))
                {
                    omegaRadPerSec = 0.0;
                }

                double deltaRad = omegaRadPerSec * dt;
                angleRad  += deltaRad;
                edgeAccum += deltaRad * (EdgesPerRev / (2.0 * Math.PI));

                bool encEnabled = ((cr1 & 0x01U) != 0) && ((smcr & 0x07U) != 0);
                if (encEnabled)
                {
                    while (edgeAccum >= 1.0)
                    {
                        StepEncoderEdge(1);
                        edgeAccum -= 1.0;
                    }
                    while (edgeAccum <= -1.0)
                    {
                        StepEncoderEdge(-1);
                        edgeAccum += 1.0;
                    }
                    UpdateInterruptLines();
                }
            }
        }

        private const uint PhysicsHz = 1000;
        private const double EdgesPerRev = 384.0;
        private const ulong Tim9ArrAddr  = 0x4001402C;
        private const ulong Tim9Ccr1Addr = 0x40014034;
        private const ulong GpioCOdrAddr = 0x40020814;
        private const ulong GpioAOdrAddr = 0x40020014;

        private readonly IMachine machine;
        private readonly IBusController sysbus;
        private readonly ISimpleManagedThread physicsThread;
        private readonly object sync = new object();

        private uint cr1, cr2, smcr, dier, sr, ccmr1, ccmr2, ccer;
        private uint cnt, psc, arr, rcr, ccr1, ccr2, ccr3, ccr4, bdtr;

        private double omegaRadPerSec;
        private double angleRad;
        private double edgeAccum;
        private long totalEdges;
        private bool stallMotor;
    }
}
