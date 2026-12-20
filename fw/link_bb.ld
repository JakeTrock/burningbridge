
ENTRY(_start)
MEMORY
{
    FLASH (rx)  : ORIGIN = 0x00000000, LENGTH = 256K
    RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 64K
}
SECTIONS
{
    .init : {
        . = ALIGN(4);
        KEEP(*(.init))
        . = ALIGN(4);
    } >FLASH AT>FLASH

    .text : {
        . = ALIGN(4);
        *(.text .text.*)
        *(.rodata .rodata.* .srodata .srodata.*)
        . = ALIGN(4);
    } >FLASH AT>FLASH

    .dalign : { . = ALIGN(4); PROVIDE(_data_vma = .); } >RAM AT>FLASH
    .dlalign : { . = ALIGN(4); PROVIDE(_data_lma = .); } >FLASH AT>FLASH

    .data : {
        *(.data .data.*)
        . = ALIGN(8);
        PROVIDE(__global_pointer$ = . + 0x800);
        *(.sdata .sdata.*)
        . = ALIGN(4);
        PROVIDE(_edata = .);
    } >RAM AT>FLASH

    .bss (NOLOAD) : {
        . = ALIGN(4);
        PROVIDE(_sbss = .);
        *(.sbss .sbss.* .bss .bss.* COMMON)
        . = ALIGN(4);
        PROVIDE(_ebss = .);
    } >RAM

    PROVIDE(_eusrstack = ORIGIN(RAM) + LENGTH(RAM));
}
