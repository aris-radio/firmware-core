// Copyright (C) 2025-2026 - ARIS Alliance
// SPDX-License-Identifier: GPL-2.0-or-later
//
// Register-level model of a Semtech SX1276 for Renode, LoRa and FSK packets.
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
            Array.Clear(reg, 0, 128); Array.Clear(fsk, 0, 128);
            queue.Clear(); irq2 = 0; synced = false;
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
            if(Fsk && Paged(address)) { if(write) WriteFsk(address, data); else result = ReadFsk(address); }
            else if(write) Write(address, data);
            else result = address == 0 ? fifo[reg[0x0D]++] : reg[address];
            if(address != 0) address = (address + 1) & 0x7F;
            return result;
        }

        public void FinishTransmission() { }

        public void ReceiveFrame(byte[] frame, IRadio sender)
        {
            var other = sender as SX1276;
            if(other != null && Fsk && other.Fsk && (reg[1] & 7) == 5 && !synced)
            {
                for(int i = 0x28; i < 0x2C; i++) if(fsk[i] != other.fsk[i]) return;
                synced = true;
                Stream(frame, 0, epoch);
                return;
            }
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

        private bool Fsk { get { return (reg[1] & 0x80) == 0; } }
        private static bool Paged(int a) { return a != 1 && !(a >= 6 && a <= 0x0C) && a != 0x40 && a != 0x42 && a != 0x4D; }

        // The chunk enters the FIFO at 50 kbit/s: the firmware has to empty it on the way
        private void Stream(byte[] frame, int from, int mine)
        {
            After(1280, mine, () =>
            {
                int i = from;
                for(; i < frame.Length && i < from + 8; i++) { if(queue.Count < 64) queue.Enqueue(frame[i]); else irq2 |= 0x10; }
                if(i < frame.Length) { Stream(frame, i, mine); return; }
                irq2 |= 0x06;
                Received++;
                Update();
            });
        }

        private void Pump(System.Collections.Generic.List<byte> sent, int mine)
        {
            After(1280, mine, () =>
            {
                for(int i = 0; i < 8 && queue.Count > 0; i++) sent.Add(queue.Dequeue());
                if(queue.Count > 0) { Pump(sent, mine); return; }
                if(sent.Count != sent[0] + 1) this.Log(LogLevel.Error, "FSK: the FIFO ran empty after {0} of {1} bytes", sent.Count, sent[0] + 1);
                else { Sent++; FrameSent?.Invoke(this, sent.ToArray()); }
                irq2 |= 0x08;
                Update();
            });
        }

        private void WriteFsk(int a, byte v)
        {
            if(a == 0) { if(queue.Count < 64) queue.Enqueue(v); else irq2 |= 0x10; }
            else if(a == 0x3F) { if((v & 0x10) != 0) { queue.Clear(); irq2 = 0; Update(); } }
            else fsk[a] = v;
        }

        private byte ReadFsk(int a)
        {
            if(a == 0) return queue.Count > 0 ? queue.Dequeue() : (byte)0;
            if(a == 0x3E) return (byte)(synced ? 3 : 0);
            if(a == 0x3F) return (byte)(irq2 | (queue.Count == 0 ? 0x40 : 0) | (queue.Count > (fsk[0x35] & 63) ? 0x20 : 0));
            if(a == 0x11) return (byte)(synced ? 120 : 240);                    // -60 or -120 dBm
            return fsk[a];
        }

        private void Flag(byte bits)
        {
            reg[0x12] |= bits;
            Update();
        }

        private void Update()
        {
            if(Fsk) { DIO0.Set((irq2 & ((reg[1] & 7) == 3 ? 0x08 : 0x04)) != 0); return; }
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
            if(Fsk)
            {
                irq2 &= 0x10; synced = false;
                if((v & 7) == 3) Pump(new System.Collections.Generic.List<byte>(), mine);
                Update();
                return;
            }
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
        private readonly System.Collections.Generic.Queue<byte> queue = new System.Collections.Generic.Queue<byte>();
        private byte irq2;
        private bool synced;
        private readonly byte[] reg = new byte[128], fsk = new byte[128], fifo = new byte[256];
        private int address, epoch;
        private bool selected, write;
    }
}
