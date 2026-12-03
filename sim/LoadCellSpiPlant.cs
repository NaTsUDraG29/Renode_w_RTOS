// =============================================================================
// Virtual SPI2 24-bit Load Cell + Flour Dispenser Physics Plant for Renode
//
// Reads MOTOR_ONE hardware outputs directly from STM32 sysbus registers:
//   - TIM9 ARR  (0x4001402C) & CCR1 (0x40014034) -> 40 kHz Vref PWM duty
//   - GPIOC ODR (0x40020814, bit 12)             -> INA
//   - GPIOA ODR (0x40020014, bit 11)             -> INB
//
// When motor runs forward (INA=1, INB=0, duty > 5%), virtual flour drops onto
// the load cell proportionally to duty cycle. The 24-bit signed raw count is
// clocked out over SPI2 as a 4-byte frame: [Status=0x00, B23..16, B15..8, B7..0].
// =============================================================================

using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.Bus;
using Antmicro.Renode.Peripherals.SPI;

namespace Antmicro.Renode.Peripherals.Sensors
{
    public class LoadCellSpiPlant : ISPIPeripheral
    {
        public LoadCellSpiPlant(IMachine machine)
        {
            this.machine = machine;
            this.sysbus = machine.SystemBus;

            this.physicsThread = machine.ObtainManagedThread(UpdatePlant, PhysicsHz);
            this.physicsThread.Start();

            Reset();
        }

        public void Reset()
        {
            weightGrams = 0.0;
            tareOffsetCounts = 50000;
            countsPerGram = 1000.0;
            maxFlowGramsPerSec = 70.0;
            txIndex = 0;
            frameBuffer[0] = 0;
            frameBuffer[1] = 0;
            frameBuffer[2] = 0;
            frameBuffer[3] = 0;
        }

        public byte Transmit(byte data)
        {
            if (txIndex == 0)
            {
                LatchCurrentSample();
            }

            byte response = (txIndex < frameBuffer.Length) ? frameBuffer[txIndex] : (byte)0x00;
            txIndex++;
            return response;
        }

        public void FinishTransmission()
        {
            txIndex = 0;
        }

        public double WeightGrams
        {
            get { return weightGrams; }
            set { weightGrams = value; }
        }

        public double MaxFlowGramsPerSec
        {
            get { return maxFlowGramsPerSec; }
            set { maxFlowGramsPerSec = value; }
        }

        private void LatchCurrentSample()
        {
            long rawCounts = tareOffsetCounts + (long)Math.Round(weightGrams * countsPerGram);
            if (rawCounts > 0x7FFFFF)
            {
                rawCounts = 0x7FFFFF;
            }
            if (rawCounts < -0x800000)
            {
                rawCounts = -0x800000;
            }

            uint u24 = (uint)(rawCounts & 0xFFFFFF);
            frameBuffer[0] = 0x00; // Status: Ready
            frameBuffer[1] = (byte)((u24 >> 16) & 0xFF);
            frameBuffer[2] = (byte)((u24 >> 8) & 0xFF);
            frameBuffer[3] = (byte)(u24 & 0xFF);
        }

        private void UpdatePlant()
        {
            uint arr  = sysbus.ReadDoubleWord(Tim9ArrAddr);
            uint ccr1 = sysbus.ReadDoubleWord(Tim9Ccr1Addr);
            uint odrC = sysbus.ReadDoubleWord(GpioCOdrAddr);
            uint odrA = sysbus.ReadDoubleWord(GpioAOdrAddr);

            bool ina = (odrC & (1U << 12)) != 0;
            bool inb = (odrA & (1U << 11)) != 0;

            double duty = (arr > 0) ? ((double)ccr1 / (double)(arr + 1U)) : 0.0;
            if (duty > 1.0)
            {
                duty = 1.0;
            }

            // Dispense flour only when BD62220 is driven Forward (INA=1, INB=0) above 5% deadband
            if (ina && !inb && (duty > 0.05))
            {
                double effectiveEffort = (duty - 0.05) / 0.95;
                double deltaGrams = maxFlowGramsPerSec * effectiveEffort * (1.0 / PhysicsHz);
                weightGrams += deltaGrams;
            }
        }

        private const uint PhysicsHz = 20;
        private const ulong Tim9ArrAddr  = 0x4001402C;
        private const ulong Tim9Ccr1Addr = 0x40014034;
        private const ulong GpioCOdrAddr = 0x40020814;
        private const ulong GpioAOdrAddr = 0x40020014;

        private readonly IMachine machine;
        private readonly IBusController sysbus;
        private readonly ISimpleManagedThread physicsThread;
        private readonly byte[] frameBuffer = new byte[4];

        private int txIndex;
        private double weightGrams;
        private long tareOffsetCounts;
        private double countsPerGram;
        private double maxFlowGramsPerSec;
    }
}
