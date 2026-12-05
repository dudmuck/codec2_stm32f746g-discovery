/* Codec2's embedded allocation hooks use Zephyr's libc heap. */
#include <stdlib.h>

#include "debug_alloc.h"

void *codec2_malloc(size_t size)
{
	return malloc(size);
}

void *codec2_calloc(size_t count, size_t size)
{
	return calloc(count, size);
}

void codec2_free(void *ptr)
{
	free(ptr);
}
