# RCC of the STM32F103: every clock is ready as soon as it is enabled
if request.IsInit:
    regs = {0: 0x83}
elif request.IsWrite:
    regs[request.Offset] = request.Value
else:
    v = regs.get(request.Offset, 0)
    if request.Offset == 0:
        v = (v & ~0x02020002) | ((v & 0x01010001) << 1)
    elif request.Offset == 4:
        v = (v & ~0xC) | ((v & 3) << 2)
    request.Value = v
