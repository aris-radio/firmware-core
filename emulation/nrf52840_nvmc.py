# Flash controller of the nRF52840: page erase. Programming goes straight to the memory.
if request.IsInit:
    regs = {}
elif request.IsWrite:
    regs[request.Offset] = request.Value
    if request.Offset == 0x508 and regs.get(0x504, 0) == 2:
        bus = self.GetMachine().SystemBus
        for a in range(request.Value & ~0xFFF, (request.Value & ~0xFFF) + 4096, 4):
            bus.WriteDoubleWord(a, 0xFFFFFFFF)
else:
    request.Value = 1 if request.Offset == 0x400 else regs.get(request.Offset, 0)
