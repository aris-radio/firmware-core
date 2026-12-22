// Copyright (C) 2025-2026 - ARIS Alliance
// SPDX-License-Identifier: GPL-2.0-or-later
//
// Register-level model of the LoRa side of a Semtech SX1276 for Renode.
// GPIO inputs: 0 = NSS, 1 = NRESET. Output: DIO0.
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Wireless;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.SPI
{
    public class SX1276 : ISPIPeripheral, IGPIOReceiver, IRadio
    {
        public SX1276(IMachine machine) { this.machine = machine; DIO0 = new GPIO(); Reset(); }

        public void Reset()
        {
            Array.Clear(reg, 0, 128);
            reg[0x01] = 0x09; reg[0x42] = 0x12; reg[0x39] = 0x12;
            address = -1; epoch++;
            DIO0.Unset();
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 0) { selected = !value; address = -1; }
            else if(!value) { Reset(); }
        }

        public byte Transmit(byte data)
        {
            if(!selected) return 0xFF;
            if(address < 0) { address = data & 0x7F; write = (data & 0x80) != 0; return 0; }
            byte result = 0;
            if(write) Write(address, data);
            else result = address == 0 ? fifo[reg[0x0D]++] : reg[address];
            if(address != 0) address = (address + 1) & 0x7F;
            return result;
        }

        public void FinishTransmission() { }

        public void ReceiveFrame(byte[] frame, IRadio sender)
        {
            var other = sender as SX1276;
            if(other == null || (reg[1] & 0x87) != 0x85 || other.reg[0x39] != reg[0x39] || (other.reg[0x1E] >> 4) != (reg[0x1E] >> 4)) return;
            Array.Copy(frame, fifo, frame.Length);
            reg[0x10] = 0; reg[0x13] = (byte)frame.Length;
            reg[0x19] = 36; reg[0x1A] = 97;                     // SNR 9 dB, -60 dBm
            Flag(0x40);
            Received++;
        }

        public int Channel { get { return reg[6] << 16 | reg[7] << 8 | reg[8]; } set { } }
        public event Action<IRadio, byte[]> FrameSent;
        public GPIO DIO0 { get; private set; }
        public int Sent { get; private set; }
        public int Received { get; private set; }

        private void Flag(byte bits)
        {
            reg[0x12] |= bits;
            Update();
        }

        private void Update()
        {
            DIO0.Set((reg[0x40] >> 6) == 0 ? (reg[0x12] & 0x40) != 0 : (reg[0x12] & 0x08) != 0);
        }

        private void Write(int a, byte v)
        {
            if(a == 0) { fifo[reg[0x0D]++] = v; return; }
            if(a == 0x42) return;
            if(a == 0x12) { reg[a] &= (byte)~v; Update(); return; }
            if(a != 1) { reg[a] = v; if(a == 0x40) Update(); return; }

            if(((reg[1] ^ v) & 0x80) != 0 && (reg[1] & 7) != 0) { this.Log(LogLevel.Error, "LoRa bit changed outside sleep mode"); v = (byte)(v ^ 0x80); }
            reg[1] = v;
            var mine = ++epoch;
            if((v & 7) == 3) After(AirtimeUs(), mine, () =>
            {
                var frame = new byte[reg[0x22]];
                Array.Copy(fifo, frame, frame.Length);
                reg[1] = (byte)((reg[1] & 0xF8) | 1);
                Sent++;
                FrameSent?.Invoke(this, frame);
                Flag(0x08);
            });
            if((v & 7) == 7) After(2000, mine, () => { reg[1] = (byte)((reg[1] & 0xF8) | 1); Flag(0x04); });
        }

        private void After(ulong us, int mine, Action what)
        {
            machine.ScheduleAction(TimeInterval.FromMicroseconds(us), _ => { if(mine == epoch) what(); });
        }

        private ulong AirtimeUs()                               // Semtech AN1200.13
        {
            int sf = reg[0x1E] >> 4, cr = (reg[0x1D] >> 1 & 7) + 4, bw = 125 << ((reg[0x1D] >> 4) - 7), low = reg[0x26] >> 3 & 1;
            double symbol = 1000.0 * (1 << sf) / bw;
            double n = Math.Max(Math.Ceiling((8.0 * reg[0x22] - 4 * sf + 28 + 16) / (4 * (sf - 2 * low))) * cr, 0) + 8;
            return (ulong)((12.25 + n) * symbol);
        }

        private readonly IMachine machine;
        private readonly byte[] reg = new byte[128], fifo = new byte[256];
        private int address, epoch;
        private bool selected, write;
    }
}
