/* newlib's constructor runner is called by the vendor startup file.
 * -nostartfiles selects that startup instead of GCC crt0, so supply its hooks.
 */
void _init(void) {}
void _fini(void) {}
