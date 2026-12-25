// Copyright (C) 2025-2026 - ARIS Alliance
// SPDX-License-Identifier: GPL-2.0-or-later
//
// Models of the Semtech SX1276 and SX1262 for Renode, LoRa and FSK packets. They hear each other.
// GPIO inputs: 0 = NSS, 1 = NRESET. Outputs: DIO0, or DIO1 and BUSY.
using System;
using Antmicro.Renode.Core;
using Antmicro.Renode.Logging;
using Antmicro.Renode.Peripherals.SPI;
using Antmicro.Renode.Peripherals.Wireless;
using Antmicro.Renode.Time;

namespace Antmicro.Renode.Peripherals.SPI
{
    public interface IArisRadio                                 // what the other end must have equal
    {
        bool Fsk { get; }
        int LoraSync { get; }
        int Sf { get; }
        uint FskSync { get; }
        bool OnAir { get; }
    }

    public static class ArisAir                                 // what the detection of activity (CAD) hears: another radio in the middle of a chunk
    {
        public static void Add(IArisRadio radio) { lock(all) { all.Add(radio); } }

        public static bool Busy(IArisRadio me)
        {
            lock(all) { return all.Exists(o => o != me && o.OnAir && !o.Fsk && o.Sf == me.Sf && ((IRadio)o).Channel == ((IRadio)me).Channel); }
        }

        private static readonly System.Collections.Generic.List<IArisRadio> all = new System.Collections.Generic.List<IArisRadio>();
    }

    public class SX1276 : ISPIPeripheral, IGPIOReceiver, IRadio, IArisRadio
    {
        public SX1276(IMachine machine) { this.machine = machine; DIO0 = new GPIO(); Reset(); ArisAir.Add(this); }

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
            var other = sender as IArisRadio;
            if(other != null && Fsk && other.Fsk && (reg[1] & 7) == 5 && !synced)
            {
                if(FskSync != other.FskSync) return;
                synced = true;
                Stream(frame, 0, epoch);
                return;
            }
            if(other == null || (reg[1] & 0x87) != 0x85 || other.Fsk || other.LoraSync != LoraSync || other.Sf != Sf) return;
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

        public int LoraSync { get { return reg[0x39]; } }
        public int Sf { get { return reg[0x1E] >> 4; } }
        public uint FskSync { get { return (uint)(fsk[0x28] << 24 | fsk[0x29] << 16 | fsk[0x2A] << 8 | fsk[0x2B]); } }
        public bool Fsk { get { return (reg[1] & 0x80) == 0; } }
        public bool OnAir { get { return (reg[1] & 7) == 3; } }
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
            if((v & 7) == 7) After(2000, mine, () => { reg[1] = (byte)((reg[1] & 0xF8) | 1); Flag((byte)(ArisAir.Busy(this) ? 0x05 : 0x04)); });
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

    public class SX1262 : ISPIPeripheral, IGPIOReceiver, IRadio, IArisRadio
    {
        public SX1262(IMachine machine) { this.machine = machine; DIO1 = new GPIO(); BUSY = new GPIO(); Reset(); ArisAir.Add(this); }

        public void Reset()
        {
            Array.Clear(reg, 0, reg.Length); Array.Clear(mod, 0, 8); Array.Clear(pkt, 0, 9);
            reg[0x740] = 0x14; reg[0x741] = 0x24; reg[0x736] = 0x0D; reg[0x6B8] = 0xA6;
            type = 0; irq = mask = 0; mode = 2; freq = 0; n = 0; epoch++;
            DIO1.Unset();
            Hold(3500);
        }

        public void OnGPIO(int number, bool value)
        {
            if(number == 1) { if(!value) Reset(); return; }
            if(!value) { n = 0; }
            else if(selected && n > 0) Run();
            selected = !value;
        }

        public byte Transmit(byte data)
        {
            if(!selected) return 0xFF;
            int i = n++ - 1;                                    // byte after the opcode
            if(i < 0)
            {
                if(BUSY.IsSet) this.Log(LogLevel.Error, "SX1262: access while BUSY");
                op = data;
                return 0x22;
            }
            c[i] = data;
            int at = c[0] << 8 | c[1];
            switch(op)
            {
            case 0x12: return i == 1 ? (byte)(irq >> 8) : (byte)irq;
            case 0x13: return i == 1 ? length : (byte)0;
            case 0x14: return i == 0 ? (byte)0 : Fsk ? (byte)120 : i == 2 ? (byte)36 : (byte)120;       // -60 dBm, SNR 9 dB
            case 0x15: return 240;
            case 0x1D: return i >= 3 ? reg[at + i - 3] : (byte)0;
            case 0x1E: return i >= 2 ? buffer[(byte)(c[0] + i - 2)] : (byte)0;
            default: return 0;
            }
        }

        public void FinishTransmission() { }

        public void ReceiveFrame(byte[] frame, IRadio sender)
        {
            var other = sender as IArisRadio;
            if(other == null || mode != 5 || other.Fsk != Fsk || (Fsk ? other.FskSync != FskSync : other.LoraSync != LoraSync || other.Sf != Sf)) return;
            if(!Fsk) { Array.Copy(frame, buffer, frame.Length); length = (byte)frame.Length; Received++; Flag(0x16); return; }
            Flag(0x0C);
            After((ulong)frame.Length * 160, epoch, () => { Array.Copy(frame, 1, buffer, 0, frame.Length - 1); length = frame[0]; Received++; Flag(0x02); });
        }

        public int Channel { get { return (int)(freq >> 6); } set { } }         // in the steps of the SX1276
        public event Action<IRadio, byte[]> FrameSent;
        public GPIO DIO1 { get; private set; }
        public GPIO BUSY { get; private set; }
        public int Sent { get; private set; }
        public int Received { get; private set; }
        public bool Fsk { get { return type == 0; } }
        public bool OnAir { get { return mode == 6; } }
        public int LoraSync { get { return (reg[0x740] & 0xF0) | reg[0x741] >> 4; } }
        public int Sf { get { return mod[0]; } }
        public uint FskSync { get { return (uint)(reg[0x6C0] << 24 | reg[0x6C1] << 16 | reg[0x6C2] << 8 | reg[0x6C3]); } }

        private void Run()
        {
            int len = n - 1;
            switch(op)
            {
            case 0x80: mode = 2 + c[0]; epoch++; break;
            case 0x02: irq &= ~(c[0] << 8 | c[1]); Update(); break;
            case 0x08: mask = c[2] << 8 | c[3]; Update(); break;
            case 0x0D: for(int i = 2; i < len; i++) reg[(c[0] << 8 | c[1]) + i - 2] = c[i]; break;
            case 0x0E: for(int i = 1; i < len; i++) buffer[(byte)(c[0] + i - 1)] = c[i]; break;
            case 0x86: freq = (uint)(c[0] << 24 | c[1] << 16 | c[2] << 8 | c[3]); break;
            case 0x89: Hold(3500); break;
            case 0x8A: type = c[0]; break;
            case 0x8B: Array.Copy(c, mod, len); break;
            case 0x8C: Array.Copy(c, pkt, len); break;
            case 0x82: mode = 5; epoch++; break;
            case 0x83:
                mode = 6;
                int size = pkt[Fsk ? 6 : 3];
                var frame = new byte[size + (Fsk ? 1 : 0)];
                Array.Copy(buffer, 0, frame, Fsk ? 1 : 0, size);
                if(Fsk) frame[0] = (byte)size;
                After(Fsk ? (ulong)(12 + size) * 160 : AirtimeUs(size), ++epoch, () => { mode = 3; Sent++; FrameSent?.Invoke(this, frame); Flag(0x01); });
                break;
            case 0xC5: mode = 7; After(5000, ++epoch, () => { mode = 3; Flag(ArisAir.Busy(this) ? 0x180 : 0x80); }); break;
            }
        }

        private void Hold(ulong us)
        {
            BUSY.Set();
            int mine = ++hold;
            machine.ScheduleAction(TimeInterval.FromMicroseconds(us), _ => { if(mine == hold) BUSY.Unset(); });
        }

        private void Flag(int bits) { irq |= bits; Update(); }
        private void Update() { DIO1.Set((irq & mask) != 0); }
        private void After(ulong us, int mine, Action what) { machine.ScheduleAction(TimeInterval.FromMicroseconds(us), _ => { if(mine == epoch) what(); }); }

        private ulong AirtimeUs(int size)
        {
            int sf = mod[0], bw = 125 << (mod[1] - 4);
            double symbol = 1000.0 * (1 << sf) / bw;
            double m = Math.Max(Math.Ceiling((8.0 * size - 4 * sf + 28 + 16) / (4 * (sf - 2 * mod[3]))) * (mod[2] + 4), 0) + 8;
            return (ulong)((12.25 + m) * symbol);
        }

        private readonly IMachine machine;
        private readonly byte[] reg = new byte[0x1000], mod = new byte[8], pkt = new byte[9], c = new byte[300], buffer = new byte[256];
        private byte op, length;
        private int n, type, irq, mask, mode, epoch, hold;
        private uint freq;
        private bool selected;
    }
}
