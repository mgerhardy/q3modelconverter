/*
===========================================================================
modelconverter - image helpers (TGA/etc -> PNG conversion for glTF).

The glTF 2.0 spec only mandates PNG and JPEG image support.  Q3 assets
typically use TGA, which Blender and most online viewers refuse to
sample.  This module decodes any stb_image-supported source (TGA, BMP,
GIF, PSD, PIC, PNM, JPEG, PNG) and re-encodes it as PNG so the embedded
texture is readable everywhere.
===========================================================================
*/

#include "mc_common.h"

#ifdef __GNUC__
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wmissing-prototypes"
#pragma GCC diagnostic ignored "-Wstrict-prototypes"
#endif

#define STB_IMAGE_IMPLEMENTATION
#define STBI_NO_HDR
#define STBI_NO_LINEAR
#define STBI_NO_THREAD_LOCALS
#include "stb_image.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

#ifdef __GNUC__
#pragma GCC diagnostic pop
#endif

typedef struct {
	unsigned char *data;
	size_t size;
	size_t cap;
} mc_blob_t;

unsigned char *mc_image_read_rgb(const char *path, int *width, int *height) {
	return stbi_load(path, width, height, NULL, 3);
}

int mc_image_write_rgb(const char *path, const unsigned char *rgb, int width, int height) {
	return stbi_write_png(path, width, height, 3, rgb, width * 3) ? 0 : -1;
}

static void blob_write(void *ctx, void *data, int size) {
	mc_blob_t *b = (mc_blob_t *)ctx;
	if (b->size + (size_t)size > b->cap) {
		size_t nc = b->cap ? b->cap * 2 : 4096;
		while (nc < b->size + (size_t)size)
			nc *= 2;
		b->data = (unsigned char *)mc_realloc(b->data, nc);
		b->cap = nc;
	}
	memcpy(b->data + b->size, data, (size_t)size);
	b->size += (size_t)size;
}

int mc_image_limit_size(const char *path, int max_dimension) {
	const char *ext = strrchr(path, '.');
	if (!ext || (strcmp(ext, ".jpg") && strcmp(ext, ".png") && strcmp(ext, ".tga")))
		return 0;
	int w, h, comp;
	if (max_dimension < 1)
		return -1;
	if (!stbi_info(path, &w, &h, &comp))
		return 0;
	int longest = w > h ? w : h;
	if (longest <= max_dimension)
		return 0;

	unsigned char *src = stbi_load(path, &w, &h, &comp, 0);
	if (!src)
		return -1;
	int width = (int)((int64_t)w * max_dimension / longest);
	int height = (int)((int64_t)h * max_dimension / longest);
	if (width < 1)
		width = 1;
	if (height < 1)
		height = 1;
	unsigned char *dst = mc_malloc((size_t)width * height * comp);
	for (int y = 0; y < height; ++y) {
		int y0 = (int)((int64_t)y * h / height);
		int y1 = (int)((int64_t)(y + 1) * h / height);
		for (int x = 0; x < width; ++x) {
			int x0 = (int)((int64_t)x * w / width);
			int x1 = (int)((int64_t)(x + 1) * w / width);
			uint64_t sum[4] = {0};
			uint64_t count = (uint64_t)(x1 - x0) * (y1 - y0);
			for (int sy = y0; sy < y1; ++sy) {
				const unsigned char *pixel = src + ((size_t)sy * w + x0) * comp;
				for (int sx = x0; sx < x1; ++sx, pixel += comp)
					for (int c = 0; c < comp; ++c)
						sum[c] += pixel[c];
			}
			for (int c = 0; c < comp; ++c)
				dst[((size_t)y * width + x) * comp + c] = (unsigned char)((sum[c] + count / 2) / count);
		}
	}
	stbi_image_free(src);

	mc_blob_t blob = {0};
	int encoded;
	if (!strcmp(ext, ".jpg"))
		encoded = stbi_write_jpg_to_func(blob_write, &blob, width, height, comp, dst, 92);
	else if (!strcmp(ext, ".tga"))
		encoded = stbi_write_tga_to_func(blob_write, &blob, width, height, comp, dst);
	else
		encoded = stbi_write_png_to_func(blob_write, &blob, width, height, comp, dst, width * comp);
	free(dst);
	int result = encoded ? mc_write_file(path, blob.data, blob.size) : -1;
	free(blob.data);
	if (result == 0)
		MC_LOG("image: resized '%s' from %dx%d to %dx%d\n", path, w, h, width, height);
	return result;
}

unsigned char *mc_image_to_png(const unsigned char *src, size_t src_size, size_t *out_size) {
	int w = 0, h = 0, comp = 0;
	unsigned char *pixels = stbi_load_from_memory(src, (int)src_size, &w, &h, &comp, 0);
	if (!pixels)
		return NULL;
	mc_blob_t blob = {0};
	int rc = stbi_write_png_to_func(blob_write, &blob, w, h, comp, pixels, w * comp);
	stbi_image_free(pixels);
	if (!rc) {
		free(blob.data);
		return NULL;
	}
	*out_size = blob.size;
	return blob.data;
}

/* Generate a 64x64 magenta/black checkerboard PNG to use as a visible
   placeholder when a referenced texture is missing on disk.  The hot-pink
   tint makes missing textures obvious in any viewer (matches the long-
   standing "missing material" convention used by Source / Quake tools). */
unsigned char *mc_image_make_missing_placeholder(size_t *out_size) {
	const int W = 64, H = 64, C = 4, CELL = 8;
	unsigned char *pixels = (unsigned char *)mc_malloc((size_t)W * H * C);
	if (!pixels)
		return NULL;
	for (int y = 0; y < H; ++y) {
		for (int x = 0; x < W; ++x) {
			int cell = ((x / CELL) + (y / CELL)) & 1;
			unsigned char *p = &pixels[(y * W + x) * C];
			if (cell) {
				p[0] = 255; p[1] = 0; p[2] = 255; /* magenta */
			} else {
				p[0] = 0; p[1] = 0; p[2] = 0; /* black */
			}
			p[3] = 255;
		}
	}
	mc_blob_t blob = {0};
	int rc = stbi_write_png_to_func(blob_write, &blob, W, H, C, pixels, W * C);
	free(pixels);
	if (!rc) {
		free(blob.data);
		return NULL;
	}
	*out_size = blob.size;
	return blob.data;
}

/* Resolve a virtual Q3 texture path (e.g. "models/foo/bar.tga") to an
   on-disk file by searching `roots` in order.  Tries the path as-is
   first, then substitutes the file extension with the most common image
   extensions.  Writes the resolved absolute path into `out_resolved`
   and returns 1 if the file was found, 0 otherwise. */
int mc_find_texture_file(const char *texPath, const char *const *roots, char *out_resolved, size_t out_size) {
	if (!texPath || !texPath[0])
		return 0;

	char stem[MC_MAX_PATH];
	mc_q_strncpy(stem, texPath, sizeof(stem));
	mc_strip_extension(stem);

	const char *orig_ext = strrchr(texPath, '.');
	static const char *fallback_exts[] = {".png", ".tga", ".jpg", ".jpeg", ".webp", NULL};

	for (int rr = 0; !roots || roots[rr]; ++rr) {
		const char *root = roots ? roots[rr] : "";
		if (!root)
			break;
		for (int ei = -1; ei < 0 || fallback_exts[ei]; ++ei) {
			const char *ext = (ei < 0) ? (orig_ext ? orig_ext : "") : fallback_exts[ei];
			if (ei < 0 && !ext[0])
				continue;
			char rel[MC_MAX_PATH];
			snprintf(rel, sizeof(rel), "%s%s", stem, ext);
			char abs[MC_MAX_PATH];
			if (root[0])
				mc_join_path(abs, sizeof(abs), root, rel);
			else
				mc_q_strncpy(abs, rel, sizeof(abs));
			FILE *f = fopen(abs, "rb");
			if (f) {
				fclose(f);
				mc_q_strncpy(out_resolved, abs, out_size);
				return 1;
			}
		}
		if (!roots)
			break;
	}
	return 0;
}
