"""Optional diagnostic-only build with Clang/LLD; GCC CMake is the normal path."""
from pathlib import Path
import re
import shutil
import subprocess

here = Path(__file__).resolve().parent
root = here.parents[1]
out = root / 'build' / 'clang_diagnostic'
out.mkdir(parents=True, exist_ok=True)
for tool in ('clang', 'ld.lld', 'llvm-objcopy'):
    if not shutil.which(tool):
        raise SystemExit(f'Missing tool: {tool}')
cmake = (root / 'cmake/stm32cubemx/CMakeLists.txt').read_text()
paths = re.findall(r'\$\{CMAKE_CURRENT_SOURCE_DIR\}/../../([^\s\)]+)', cmake)
incs = [root / p for p in paths if (root / p).is_dir()]
sources = [root / p for p in paths if p.endswith(('.c','.s')) and not p.endswith(('sysmem.c','syscalls.c'))]
sources += [here / 'runtime.c', here / 'div.S']
flags = ['clang','--target=arm-none-eabi','-mcpu=cortex-m4','-mthumb','-mfpu=fpv4-sp-d16','-mfloat-abi=hard','-ffreestanding','-fno-builtin','-ffunction-sections','-fdata-sections','-Os','-DSTM32F405xx','-DUSE_HAL_DRIVER','-I'+str(here/'shim')] + ['-I'+str(p) for p in incs]
objects = []
for src in sources:
    obj = out / (src.name + '.o')
    subprocess.run(flags + ['-c', str(src), '-o', str(obj)], check=True)
    objects.append(str(obj))
ld = (root/'STM32F405xx_FLASH.ld').read_text().replace(' (READONLY)', '')
ld = re.sub(r'^\s*lib[cmg][^ ]*\.a:.*$', '', ld, flags=re.M)
ldpath = out/'link.ld'; ldpath.write_text(ld)
elf = out/'speedybee_usb_test.elf'
subprocess.run(['ld.lld','-T',str(ldpath),'--gc-sections', '-Map='+str(out/'speedybee_usb_test.map'), *objects,'-o',str(elf)], check=True)
for fmt, ext in [('ihex','hex'),('binary','bin')]:
    subprocess.run(['llvm-objcopy','-O',fmt,str(elf),str(out/f'speedybee_usb_test.{ext}')],check=True)
print(out)
