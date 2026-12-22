# Flash controller of the STM32F103: page erase. Programming goes straight to the memory.
if request.IsInit:
    regs = {}
elif request.IsWrite:
    regs[request.Offset] = request.Value
    if request.Offset == 0x10 and (request.Value & 0x42) == 0x42:
        page = regs.get(0x14, 0) & ~0x3FF
        bus = self.GetMachine().SystemBus
        for a in range(page, page + 1024, 4):
            bus.WriteDoubleWord(a, 0xFFFFFFFF)
else:
    request.Value = regs.get(request.Offset, 0) if request.Offset != 0x0C else 0
