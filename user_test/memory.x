/*
 * ORIGIN is the load address (bootcmd's, uart_boot's). 8 MiB for the image, .bss and
 * stacks, then a 64 MiB heap for the tables and the processes' pages.
 */
MEMORY
{
    RAM : ORIGIN = 0x40008000, LENGTH = 72M
}

__heap_size = 64M;
