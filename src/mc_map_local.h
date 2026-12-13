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
int mc_map_bake_probe(const mc_map_bake *bake, const double point[3], const double outward[3],
					  double distance, double hit[3], double normal[3], unsigned char rgb[3]);
void mc_map_bake_voxels(const mc_map_bake *bake, const double origin[3], double step,
					   const int size[3], unsigned char *cells);
int mc_map_check_geometry(const mc_model_t *m, double scale, size_t *triangles);
void mc_map_texture_basis(const double n[3], double x[3], double y[3]);
void mc_map_write_face(FILE *f, const double a[3], const double b[3], const double c[3],
					   const double matrix[2][3], const char *shader);
void mc_map_shader(const mc_surface_t *s, char name[MC_MAX_QPATH]);

#endif
