/* Sweep a point or an axis-aligned box against the world brushes in IBSP v46. */
#include "mc_common.h"

typedef struct {
	const unsigned char *data;
	size_t count;
} lump_t;

static uint32_t read_u32(const unsigned char *p) {
	return (uint32_t)p[0] | (uint32_t)p[1]<<8 | (uint32_t)p[2]<<16 | (uint32_t)p[3]<<24;
}

static float read_float(const unsigned char *p) {
	uint32_t bits = read_u32(p);
	float value;
	memcpy(&value,&bits,sizeof(value));
	return value;
}

static lump_t lump(const unsigned char *data, size_t size, int index, size_t stride) {
	size_t offset = read_u32(data+8+8*index), length = read_u32(data+12+8*index);
	if (offset > size || length > size-offset || length%stride)
		return (lump_t){0};
	return (lump_t){data+offset,length/stride};
}

int mc_trace_bsp(const char *path, const double start[3], const double end[3],
				 const double half[3]) {
	size_t size;
	unsigned char *data = mc_read_file(path,&size);
	if (!data)
		return -1;
	if (size < 8+17*8 || memcmp(data,"IBSP",4) || read_u32(data+4) != 46)
		goto invalid;
	lump_t shaders = lump(data,size,1,72), planes = lump(data,size,2,16);
	lump_t models = lump(data,size,7,40), brushes = lump(data,size,8,12), sides = lump(data,size,9,8);
	lump_t surfaces = lump(data,size,13,104), lightmaps = lump(data,size,14,128*128*3);
	if (!shaders.data || !planes.data || !models.count || !brushes.data || !sides.data ||
		!surfaces.data || !lightmaps.data)
		goto invalid;
	size_t first = read_u32(models.data+32), count = read_u32(models.data+36);
	if (first > brushes.count || count > brushes.count-first)
		goto invalid;
	unsigned mask = half[0] || half[1] || half[2] ? 0x10001u : 1u;
	double fraction = 1;
	int startsolid = 0, allsolid = 0;
	for (size_t i = first; i < first+count; ++i) {
		const unsigned char *brush = brushes.data+12*i;
		size_t side = read_u32(brush), n = read_u32(brush+4), shader = read_u32(brush+8);
		if (side > sides.count || n > sides.count-side || shader >= shaders.count)
			goto invalid;
		if (!n || !(read_u32(shaders.data+72*shader+68)&mask))
			continue;
		double enter = -1, leave = 1;
		int starts_out = 0, ends_out = 0, misses = 0;
		for (size_t j = side; j < side+n; ++j) {
			size_t index = read_u32(sides.data+8*j);
			if (index >= planes.count)
				goto invalid;
			const unsigned char *plane = planes.data+16*index;
			double dist = read_float(plane+12), a = -dist, b = -dist;
			for (int k = 0; k < 3; ++k) {
				double normal = read_float(plane+4*k), clip = fabs(normal)*half[k];
				a += start[k]*normal-clip;
				b += end[k]*normal-clip;
			}
			if (!isfinite(a) || !isfinite(b))
				goto invalid;
			starts_out |= a > 0;
			ends_out |= b > 0;
			if (a > 0 && b >= a)
				misses = 1;
			else if (a > b)
				enter = fmax(enter,(a-.125)/(a-b));
			else if (a < b)
				leave = fmin(leave,(a+.125)/(a-b));
		}
		if (misses)
			continue;
		if (!starts_out) {
			startsolid = 1;
			if (!ends_out) {
				allsolid = 1;
				fraction = 0;
			}
		} else if (enter < leave && enter > -1) {
			fraction = fmin(fraction,fmax(0,enter));
		}
	}
	printf("fraction %.9g  startsolid %d  allsolid %d\n",fraction,startsolid,allsolid);
	printf("world brushes %zu  brush sides %zu  draw surfaces %zu  lightmaps %zu\n",
		   count,sides.count,surfaces.count,lightmaps.count);
	free(data);
	return 0;

invalid:
	free(data);
	MC_ERR("bsp: invalid or unsupported collision data in '%s' (expected IBSP v46)\n",path);
	return -1;
}
