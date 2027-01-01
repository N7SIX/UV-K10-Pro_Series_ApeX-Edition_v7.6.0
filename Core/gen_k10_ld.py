#!/usr/bin/env python3
"""
Generate K10 linker script from template.
Reads environment variables FLASH_ORIGIN, FLASH_LENGTH, ENABLE_MULTIBOOT_OVERLAY.
"""
import os
import sys
import re

def main():
    if len(sys.argv) != 3:
        print("Usage: gen_k10_ld.py <input_template> <output_file>")
        sys.exit(1)
    
    input_file = sys.argv[1]
    output_file = sys.argv[2]
    
    flash_origin = os.environ.get('FLASH_ORIGIN', '0x08002000')
    flash_length = os.environ.get('FLASH_LENGTH', '120K')
    enable_multiboot_overlay = os.environ.get('ENABLE_MULTIBOOT_OVERLAY', 'ON')
    
    with open(input_file, 'r') as f:
        content = f.read()
    
    # Replace FLASH_ORIGIN and FLASH_LENGTH
    content = content.replace('@FLASH_ORIGIN@', flash_origin)
    content = content.replace('@FLASH_LENGTH@', flash_length)
    
    # Handle multiboot overlay
    if enable_multiboot_overlay.upper() in ('ON', 'TRUE', '1', 'YES'):
        # Include the multiboot overlay section
        multiboot_section = '''
  /* Optional multiboot overlay. The restore stub is linked at the same RAM
     address as the 4 KiB PY25Q16 sector cache, but its load image remains in
     FLASH and is copied into the cache only immediately before reflashing.

     The VMA is PINNED to a fixed RAM address (ORIGIN + 0x280) so a single
     overlay-app blob runs on EVERY preset: without pinning, the sector-cache
     VMA shifts with the per-preset .data size (Fusion 0x1dc, Transfer/Max 0x1e0,
     ...), and a blob linked for one preset is refused by the loader's VMA guard
     on another. 0x280 clears the ~0x1ec of RAM used before it; the assert fails
     loudly (raise the anchor) if a preset ever needs more. */
  ASSERT((ADDR(.noncacheable) + SIZEOF(.noncacheable)) <= (ORIGIN(RAM) + 0x280),
         "RAM before the overlay exceeds the fixed 0x280 anchor - raise MB_OVERLAY_VMA")
  OVERLAY (ORIGIN(RAM) + 0x280) : NOCROSSREFS AT (LOADADDR(.data) + SIZEOF(.data))
  {
    .mb_ramfunc
    {
      . = ALIGN(4);
      __mb_ramfunc_start = .;
      KEEP(*(.MBRamFunc))
      KEEP(*(.MBRamFunc*))
      . = ALIGN(4);
      __mb_ramfunc_end = .;
    }

    .mb_workspace
    {
      . = ALIGN(4);
      __mb_workspace_start = .;
      KEEP(*(.bss.mb_workspace))
      KEEP(*(.bss.mb_workspace*))
      . = ALIGN(4);
      __mb_workspace_end = .;
    }
  } >RAM

  __mb_ramfunc_load_start = LOADADDR(.mb_ramfunc);
  __mb_ramfunc_size = SIZEOF(.mb_ramfunc);
  __mb_workspace_size = SIZEOF(.mb_workspace);

  ASSERT(__mb_ramfunc_size <= __mb_workspace_size,
         "Multiboot RAM stub does not fit in PY25Q16 sector-cache overlay")
  ASSERT((__mb_ramfunc_size == 0) || (__mb_workspace_size == 0x1000),
         "Multiboot overlay workspace is not the 4 KiB sector cache")
  ASSERT((__mb_ramfunc_size == 0) ||
         (ADDR(.mb_ramfunc) == ADDR(.mb_workspace)),
         "Multiboot RAM stub and workspace do not share the same VMA")
  ASSERT((__mb_ramfunc_size == 0) ||
         (LOADADDR(.mb_ramfunc) != ADDR(.mb_ramfunc)),
         "Multiboot RAM stub load and execution addresses must differ")
  ASSERT((LOADADDR(.mb_ramfunc) + SIZEOF(.mb_ramfunc)) <=
         (ORIGIN(FLASH) + LENGTH(FLASH)),
         "FLASH overflowed by multiboot RAM-stub load image")

  /* .mb_ramfunc is the final section with a FLASH load image. The
     noncacheable and workspace sections are NOLOAD storage in RAM only. */
  _eflash_used = LOADADDR(.mb_ramfunc) + SIZEOF(.mb_ramfunc);
'''
        content = content.replace('@MULTIBOOT_OVERLAY@', multiboot_section)
    else:
        # Remove the multiboot overlay entirely - also need to change _eflash_used to use .data instead
        multiboot_section = '''
  /* .mb_ramfunc is the final section with a FLASH load image. The
     noncacheable section is NOLOAD storage in RAM only. */
  _eflash_used = LOADADDR(.data) + SIZEOF(.data);
'''
        content = content.replace('@MULTIBOOT_OVERLAY@', multiboot_section)
    
    with open(output_file, 'w') as f:
        f.write(content)

if __name__ == '__main__':
    main()