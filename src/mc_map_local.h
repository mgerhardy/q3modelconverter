#ifndef MC_MAP_LOCAL_H
#define MC_MAP_LOCAL_H

#include "mc_common.h"

static inline double map_dot(const double a[3], const double b[3]) {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

static inline void map_cross(const double a[3], const double b[3], double r[3]) {
	r[0] = a[1]*b[2] - a[2]*b[1];
	r[1] = a[2]*b[0] - a[0]*b[2];
	r[2] = a[0]*b[1] - a[1]*b[0];
}

static inline void map_difference(const double a[3], const double b[3], double r[3]) {
	for (int k = 0; k < 3; ++k)
		r[k] = a[k] - b[k];
}

typedef struct mc_map_bake mc_map_bake;

mc_map_bake *mc_map_bake_create(const mc_surface_t *surface, double scale, const char *image,
							   const char *directory, const char *shader_prefix, int surface_index);
int mc_map_bake_region(mc_map_bake *bake, const double origin[3], const double n[3], const double x[3],
					   const double y[3], const double box[2][2], const double (**uv)[3], const char **shader);
int mc_map_bake_finish(mc_map_bake *bake);

#endif
