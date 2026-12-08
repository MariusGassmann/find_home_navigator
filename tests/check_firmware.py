"""Run one portable-firmware smoke check on an emulated Cortex-M4."""
from pathlib import Path
import shutil
import subprocess
import sys
from unicorn import Uc,UC_ARCH_ARM,UC_MODE_THUMB,UC_MODE_MCLASS
from unicorn.arm_const import UC_ARM_REG_SP,UC_ARM_REG_LR,UC_ARM_REG_PC,UC_ARM_REG_R0

root=Path(__file__).resolve().parents[1]
out=root/'build/check'; out.mkdir(parents=True,exist_ok=True)
gcc=shutil.which('arm-none-eabi-gcc')
if not gcc: sys.exit('Put arm-none-eabi-gcc on PATH')
script=out/'check.ld'
script.write_text('ENTRY(check_main)\nSECTIONS { . = 0x10000; .text : { *(.text*) *(.rodata*) } '
                  '.data : { *(.data*) } .bss : { *(.bss*) *(COMMON) } end = .; }')
sources=[root/'Core/Src'/name for name in ('gnss.c','heading.c','north.c','navigator.c','matrix.c')]
elf=out/'check.elf'; binary=out/'check.bin'
subprocess.run([gcc,'-mcpu=cortex-m4','-mthumb','-mfloat-abi=soft','-O1','-ffreestanding',
                '-fno-builtin','-nostdlib','--specs=nano.specs','-Wall','-Wextra','-Werror',
                '-I',str(root/'Core/Inc'),*map(str,sources),str(root/'tests/firmware_check.c'),
                '-T',str(script),'-o',str(elf),'-lm','-lc','-lnosys','-lgcc'],check=True)
subprocess.run([shutil.which('arm-none-eabi-objcopy'),'-O','binary',str(elf),str(binary)],check=True)
symbols=subprocess.check_output([shutil.which('arm-none-eabi-nm'),str(elf)],text=True)
entry=next(int(line.split()[0],16) for line in symbols.splitlines() if line.endswith(' check_main'))
cpu=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
cpu.mem_map(0x10000,0x10000); cpu.mem_write(0x10000,binary.read_bytes())
cpu.mem_map(0x20000000,0x10000); cpu.reg_write(UC_ARM_REG_SP,0x20010000)
cpu.reg_write(UC_ARM_REG_LR,0x1f001)
cpu.emu_start(entry|1,0x1f000,count=100000000)
if cpu.reg_read(UC_ARM_REG_PC)!=0x1f000: sys.exit('Check did not return')
result=cpu.reg_read(UC_ARM_REG_R0)
if result: sys.exit(f'Check failed at tests/firmware_check.c:{result}')
print('PASS: startup bias / wake reuse, A drift vs B correction, 45-degree tilt compensation, GNSS-home-sleep-arrival workflow')
