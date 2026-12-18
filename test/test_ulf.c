/* host-only (tests / simulator): empty in Arduino and PlatformIO builds, where a
 * firmware tree that includes this repo as a submodule compiles every source file */
#if !defined(ARDUINO)

/* the .ulf written by tools/ulf.py must decode with the C core */
#include "../src/ulink.h"
#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv)
{
	static uint8_t buf[70000];
	if (argc != 2) return 2;
	FILE *f = fopen(argv[1], "rb");
	if (!f) return 2;
	size_t n = fread(buf, 1, sizeof(buf), f);
	fclose(f);
	ulink_image_header_t h;
	if (n < ULINK_HEADER_LEN || !ulink_header_decode(&h, buf)) { puts("header rejected"); return 1; }
	if (h.size != n - ULINK_HEADER_LEN || ulink_crc32(buf + ULINK_HEADER_LEN, h.size) != h.crc32) { puts("image rejected"); return 1; }
	printf("ulf ok: module %#x v%d.%d.%d %u bytes\n", h.module_type, h.fw_major, h.fw_minor, h.fw_patch, (unsigned)h.size);
	return 0;
}

#endif /* !defined(ARDUINO) */
