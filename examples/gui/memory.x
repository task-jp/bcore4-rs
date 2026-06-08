/* ATSAMD51P19A (Wio Terminal): 512KB flash / 192KB RAM。
 * UF2 ブートローダが先頭 16KB(0x0000-0x3FFF) を占有するため、
 * アプリのフラッシュ ORIGIN は 0x4000 から。 */
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00004000, LENGTH = 512K - 16K
  RAM   (xrw): ORIGIN = 0x20000000, LENGTH = 192K
}

_stack_start = ORIGIN(RAM) + LENGTH(RAM);
