/* Fit editable Quake 3 brush and patch regions to a static mesh. */

#include "mc_map_local.h"

#define MAP_BRUSH_DEPTH 0.5
#define MAP_COORD_LIMIT 65536.0
#define MAP_FIT_TRIANGLES 1100
#define MAP_POLYGON_SIDES 12
#define MAP_REGION_FACES 48

int mc_map_texture_directory(const char *path, char dir[MC_MAX_PATH], char prefix[MC_MAX_QPATH]) {
	char map_dir[MC_MAX_PATH], root[MC_MAX_PATH], textures[MC_MAX_PATH], name[MC_MAX_PATH];
	if (strlen(path) >= MC_MAX_PATH)
		return -1;
	mc_dirname(path, map_dir, sizeof(map_dir));
	if (!strcasecmp(mc_basename(map_dir), "maps"))
		mc_dirname(map_dir, root, sizeof(root));
	else
		mc_q_strncpy(root, map_dir, sizeof(root));
	if (mc_guess_format(path) == MC_FMT_MD3) {
		char ancestor[MC_MAX_PATH], parent[MC_MAX_PATH];
		mc_q_strncpy(ancestor, map_dir, sizeof(ancestor));
		while (ancestor[0] && strcmp(ancestor, ".")) {
			mc_dirname(ancestor, parent, sizeof(parent));
			if (!strcasecmp(mc_basename(ancestor), "models")) {
				mc_q_strncpy(root, parent, sizeof(root));
				break;
			}
			mc_q_strncpy(ancestor, parent, sizeof(ancestor));
		}
	}
	if (!root[0])
		mc_q_strncpy(root, "/", sizeof(root));
	mc_q_strncpy(name, mc_basename(path), sizeof(name));
	mc_strip_extension(name);
	for (char *c = name; *c; ++c) {
		if (*c >= 'A' && *c <= 'Z') *c += 'a' - 'A';
		if (!(*c >= 'a' && *c <= 'z') && !(*c >= '0' && *c <= '9') && *c != '_' && *c != '-')
			*c = '_';
	}
	snprintf(prefix, MC_MAX_QPATH, "textures/mc_%.24s", name);
	if (strlen(root) + strlen(prefix) + 34 >= MC_MAX_PATH)
		return -1;
	mc_join_path(textures, sizeof(textures), root, "textures");
	mc_join_path(dir, MC_MAX_PATH, root, prefix);
	mc_ensure_directory(textures);
	mc_ensure_directory(dir);
	return 0;
}

void mc_copy_map_textures(const char *path, mc_model_t *m, const char *const *asset_roots) {
	char dest[MC_MAX_PATH] = "", prefix[MC_MAX_QPATH];
	for (int i = 0; i < m->numSurfaces; ++i) {
		mc_surface_t *s = &m->surfaces[i];
		if (s->lod != 0 || !strncasecmp(s->shader, "textures/", 9) ||
			(!s->shader[0] && !s->texture[0]))
			continue;
		const char *source = s->texture[0] ? s->texture : s->shader;
		char resolved[MC_MAX_PATH];
		if (!mc_find_texture_file(source, asset_roots, resolved, sizeof(resolved)))
			continue;
		const char *ext = strrchr(mc_basename(resolved), '.');
		if (!ext || (strcasecmp(ext, ".jpg") && strcasecmp(ext, ".jpeg") &&
					 strcasecmp(ext, ".png") && strcasecmp(ext, ".tga")))
			continue;
		if (!dest[0] && mc_map_texture_directory(path, dest, prefix) != 0)
			return;
		char name[32], output[MC_MAX_PATH];
		const char *suffix = ".jpg";
		if (!strcasecmp(ext, ".png")) suffix = ".png";
		if (!strcasecmp(ext, ".tga")) suffix = ".tga";
		snprintf(name, sizeof(name), "surface_%d%s", i, suffix);
		mc_join_path(output, sizeof(output), dest, name);
		size_t size;
		unsigned char *data = mc_read_file(resolved, &size);
		if (!data)
			continue;
		int rc = mc_write_file(output, data, size);
		free(data);
		if (rc != 0)
			continue;
		mc_join_path(s->texture, sizeof(s->texture), prefix, name);
		mc_strip_extension(name);
		mc_join_path(s->shader, sizeof(s->shader), prefix, name);
	}
}

int mc_map_check_geometry(const mc_model_t *m, double scale, size_t *triangles) {
	*triangles = 0;
	if (m->numFrames < 1 || !isfinite(scale) || scale <= 0.0) {
		MC_ERR("map: need a static pose and a positive finite scale\n");
		return -1;
	}
	for (int i = 0; i < m->numSurfaces; ++i) {
		const mc_surface_t *s = &m->surfaces[i];
		if (s->lod != 0 || s->numTris == 0)
			continue;
		if (!s->xyz || !s->indices || s->numVerts <= 0 || s->numTris < 0) {
			MC_ERR("map: incomplete geometry on surface '%s'\n", s->name);
			return -1;
		}
		for (size_t j = 0; j < (size_t)s->numVerts * 3; ++j) {
			double p = s->xyz[j] * scale;
			if (!isfinite(p) || fabs(p) >= MAP_COORD_LIMIT - MAP_BRUSH_DEPTH) {
				MC_ERR("map: surface '%s' is outside world bounds; check --map-scale\n", s->name);
				return -1;
			}
		}
		for (size_t j = 0; j < (size_t)s->numTris * 3; ++j) {
			if (s->indices[j] < 0 || s->indices[j] >= s->numVerts) {
				MC_ERR("map: triangle index out of range on surface '%s'\n", s->name);
				return -1;
			}
		}
		*triangles += (size_t)s->numTris;
	}
	if (*triangles == 0) {
		MC_ERR("map: no base LOD triangles\n");
		return -1;
	}
	return 0;
}

/* The brushDef texture basis is defined by q3map2's ComputeAxisBase. */
void mc_map_texture_basis(const double n[3], double x[3], double y[3]) {
	double nx = fabs(n[0]) < 1e-6 ? 0.0 : n[0];
	double ny = fabs(n[1]) < 1e-6 ? 0.0 : n[1];
	double nz = fabs(n[2]) < 1e-6 ? 0.0 : n[2];
	double yaw = atan2(ny, nx);
	double pitch = -atan2(nz, hypot(nx, ny));
	x[0] = -sin(yaw); x[1] = cos(yaw); x[2] = 0.0;
	y[0] = -sin(pitch) * cos(yaw);
	y[1] = -sin(pitch) * sin(yaw);
	y[2] = -cos(pitch);
}

static const double default_matrix[2][3] = {{1.0 / 64, 0, 0}, {0, 1.0 / 64, 0}};

static void face_matrix(const double p[3][3], const double n[3],
						const double uv[3][2], double matrix[2][3]) {
	double x[3], y[3], u[3], v[3];
	mc_map_texture_basis(n, x, y);
	for (int i = 0; i < 3; ++i) {
		u[i] = map_dot(p[i], x);
		v[i] = map_dot(p[i], y);
	}
	double du1 = u[1] - u[0], du2 = u[2] - u[0];
	double dv1 = v[1] - v[0], dv2 = v[2] - v[0];
	double det = du1 * dv2 - du2 * dv1;
	memcpy(matrix, default_matrix, sizeof(default_matrix));
	if (fabs(det) < 1e-9)
		return;
	for (int k = 0; k < 2; ++k) {
		if (uv[0][k] == uv[1][k] && uv[0][k] == uv[2][k])
			continue;
		matrix[k][0] = ((uv[1][k] - uv[0][k]) * dv2 - (uv[2][k] - uv[0][k]) * dv1) / det;
		matrix[k][1] = (du1 * (uv[2][k] - uv[0][k]) - du2 * (uv[1][k] - uv[0][k])) / det;
		matrix[k][2] = uv[0][k] - matrix[k][0] * u[0] - matrix[k][1] * v[0];
	}
}

void mc_map_write_face(FILE *f, const double a[3], const double b[3], const double c[3],
					   const double matrix[2][3], const char *shader) {
	fprintf(f, "( %.10g %.10g %.10g ) ( %.10g %.10g %.10g ) ( %.10g %.10g %.10g ) "
			"( ( %.10g %.10g %.10g ) ( %.10g %.10g %.10g ) ) %s 134217728 0 0\n",
			a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2],
			matrix[0][0], matrix[0][1], matrix[0][2], matrix[1][0], matrix[1][1], matrix[1][2], shader);
}

void mc_map_shader(const mc_surface_t *s, char name[MC_MAX_QPATH]) {
	const char *shader = s->shader;
	if (!strncasecmp(shader, "textures/", 9))
		shader += 9;
	mc_q_strncpy(name, shader, MC_MAX_QPATH);
	for (char *p = name; *p; ++p)
		if (*p == '\\') *p = '/';
	mc_strip_extension(name);
	const char *valid = "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_./+-";
	if (!name[0] || strlen(name) >= MC_MAX_QPATH - 9 || name[0] == '/' || strstr(name, "..") ||
		name[strspn(name, valid)])
		mc_q_strncpy(name, "common/white", MC_MAX_QPATH);
}

typedef struct {
	int vertex, other, neighbor;
} border_t;

typedef struct {
	double normal[3], area;
	int adjacent[3];
} facet_t;

typedef struct {
	int a, b, face, side;
} edge_t;

typedef struct {
	int face;
	double area;
} seed_t;

typedef struct {
	border_t sides[MAP_POLYGON_SIDES];
	int size;
	int faces[MAP_REGION_FACES], numFaces;
	int patch;
} region_t;

typedef struct {
	const mc_surface_t *surface;
	double (*points)[3];
	facet_t *facets;
	unsigned char *used;
	double plane_error, curve_error;
} mesh_t;

static int edge_order(const void *a, const void *b) {
	const edge_t *x = a, *y = b;
	if (x->a != y->a)
		return x->a < y->a ? -1 : 1;
	return (x->b > y->b) - (x->b < y->b);
}

static int seed_order(const void *a, const void *b) {
	const seed_t *x = a, *y = b;
	if (x->area != y->area)
		return x->area > y->area ? -1 : 1;
	return x->face - y->face;
}

static void build_facets(mesh_t *mesh, seed_t *seeds) {
	const mc_surface_t *s = mesh->surface;
	edge_t *edges = mc_malloc((size_t)s->numTris * 3 * sizeof(*edges));
	for (int i = 0; i < s->numTris; ++i) {
		const int *v = s->indices + 3*(size_t)i;
		facet_t *f = &mesh->facets[i];
		double a[3], b[3];
		map_difference(mesh->points[v[2]], mesh->points[v[0]], a);
		map_difference(mesh->points[v[1]], mesh->points[v[0]], b);
		map_cross(a, b, f->normal);
		double length = sqrt(map_dot(f->normal, f->normal));
		f->area = 0.5 * length;
		seeds[i] = (seed_t){i, f->area};
		for (int k = 0; k < 3; ++k) {
			if (length > 1e-8)
				f->normal[k] /= length;
			f->adjacent[k] = -1;
			int p = v[k], q = v[(k+1)%3];
			edges[3*(size_t)i+k] = (edge_t){p < q ? p : q, p < q ? q : p, i, k};
		}
	}
	size_t numEdges = (size_t)s->numTris * 3;
	qsort(edges, numEdges, sizeof(*edges), edge_order);
	for (size_t i = 0; i < numEdges;) {
		size_t next = i+1;
		while (next < numEdges && edge_order(&edges[i], &edges[next]) == 0)
			++next;
		if (next == i+2) {
			edge_t a = edges[i], b = edges[i+1];
			const int *indices = s->indices;
			if (a.face != b.face && indices[3*(size_t)a.face+a.side] != indices[3*(size_t)b.face+b.side]) {
				mesh->facets[a.face].adjacent[a.side] = b.face;
				mesh->facets[b.face].adjacent[b.side] = a.face;
			}
		}
		i = next;
	}
	free(edges);
	qsort(seeds, (size_t)s->numTris, sizeof(*seeds), seed_order);
}

static border_t facet_side(const mesh_t *mesh, int face, int i) {
	const int *v = mesh->surface->indices + 3*(size_t)face;
	return (border_t){v[i], v[(i+1)%3], mesh->facets[face].adjacent[i]};
}

static int fits_outline(const mesh_t *mesh, const border_t *sides, int count, const double n[3], int patch) {
	double center[3] = {0};
	if (patch)
		for (int i = 0; i < count; ++i)
			for (int k = 0; k < 3; ++k)
				center[k] += mesh->points[sides[i].vertex][k]/count;
	for (int i = 0; i < count; ++i) {
		const double *a = mesh->points[sides[i].vertex];
		double edge[3], d[3], c[3];
		map_difference(mesh->points[sides[i].other], a, edge);
		/* A patch fan can follow a concave outline if its center sees every edge. */
		for (int j = 0; j < (patch ? 1 : count); ++j) {
			const double *point = patch ? center : mesh->points[sides[j].vertex];
			map_difference(point, a, d);
			map_cross(edge, d, c);
			if (map_dot(c, n) > 1e-5 * sqrt(map_dot(edge, edge)))
				return 0;
		}
	}
	return 1;
}

static int grow_outline(const mesh_t *mesh, region_t *region, int face, const double n[3]) {
	border_t loose[MAP_POLYGON_SIDES + 3], sorted[MAP_POLYGON_SIDES];
	int count = region->size;
	memcpy(loose, region->sides, (size_t)count * sizeof(*loose));
	for (int k = 0; k < 3; ++k) {
		border_t edge = facet_side(mesh, face, k);
		int other = 0;
		while (other < count && (loose[other].other != edge.vertex || loose[other].vertex != edge.other))
			++other;
		if (other < count)
			loose[other] = loose[--count];
		else
			loose[count++] = edge;
	}
	if (count < 3 || count > MAP_POLYGON_SIDES)
		return 0;

	sorted[0] = loose[--count];
	int size = count + 1;
	for (int i = 1; i < size; ++i) {
		int j = 0;
		while (j < count && loose[j].vertex != sorted[i-1].other)
			++j;
		if (j == count)
			return 0;
		sorted[i] = loose[j];
		loose[j] = loose[--count];
	}
	if (sorted[size-1].other != sorted[0].vertex || !fits_outline(mesh, sorted, size, n, region->patch))
		return 0;
	memcpy(region->sides, sorted, (size_t)size * sizeof(*sorted));
	region->size = size;
	region->faces[region->numFaces++] = face;
	return 1;
}

static region_t fit_region(mesh_t *mesh, int seed, int patch) {
	region_t result = {.size = 3, .faces = {seed}, .numFaces = 1, .patch = patch};
	for (int i = 0; i < 3; ++i)
		result.sides[i] = facet_side(mesh, seed, i);
	mesh->used[seed] = 1;
	const double *n = mesh->facets[seed].normal;
	const double *origin = mesh->points[result.sides[0].vertex];
	double maxAngle = patch ? 0.57 : 0.985;
	double tolerance = patch ? mesh->curve_error : mesh->plane_error;
	int grew = 1;
	while (grew && result.numFaces < MAP_REGION_FACES) {
		grew = 0;
		for (int i = 0; i < result.size; ++i) {
			int next = result.sides[i].neighbor;
			if (next < 0 || mesh->used[next] || map_dot(mesh->facets[next].normal, n) < maxAngle)
				continue;
			const int *v = mesh->surface->indices + 3*(size_t)next;
			int onSurface = 1;
			for (int k = 0; k < 3; ++k) {
				double d[3];
				map_difference(mesh->points[v[k]], origin, d);
				if (fabs(map_dot(d, n)) > tolerance)
					onSurface = 0;
			}
			if (onSurface && grow_outline(mesh, &result, next, n)) {
				mesh->used[next] = 1;
				grew = 1;
				break;
			}
		}
	}
	return result;
}

/* A fitted convex closed shell becomes one solid instead of separate wall brushes. */
static int fits_solid(const mesh_t *mesh, const region_t *regions, int count) {
	if (count < 4 || count > MAP_POLYGON_SIDES)
		return 0;
	for (int f = 0; f < mesh->surface->numTris; ++f) {
		if (mesh->facets[f].area < 1e-8)
			continue;
		for (int k = 0; k < 3; ++k)
			if (mesh->facets[f].adjacent[k] < 0)
				return 0;
	}
	for (int i = 0; i < count; ++i) {
		const region_t *r = &regions[i];
		if (r->patch && r->numFaces != 1)
			return 0;
		const double *n = mesh->facets[r->faces[0]].normal;
		int vertex = mesh->surface->indices[3*(size_t)r->faces[0]];
		double dist = map_dot(n, mesh->points[vertex]);
		for (int j = 0; j < i; ++j)
			if (map_dot(n, mesh->facets[regions[j].faces[0]].normal) > 1.0 - 1e-8)
				return 0;
		for (int t = 0; t < mesh->surface->numTris; ++t) {
			const int *v = mesh->surface->indices + 3*(size_t)t;
			for (int k = 0; k < 3; ++k)
				if (map_dot(n, mesh->points[v[k]]) - dist > 1e-4)
					return 0;
		}
	}
	return 1;
}

static void get_uv(const mc_surface_t *s, int vertex, double uv[2]) {
	for (int k = 0; k < 2; ++k) {
		double value = s->st ? s->st[2*(size_t)vertex+k] : 0.0;
		uv[k] = isfinite(value) ? value : 0.0;
	}
}

static void project_uv(const double p[3], const double x[3], const double y[3],
					   const double matrix[2][3], double uv[2]) {
	double s = map_dot(p, x), t = map_dot(p, y);
	for (int k = 0; k < 2; ++k)
		uv[k] = matrix[k][0]*s + matrix[k][1]*t + matrix[k][2];
}

static void write_patch_point(FILE *f, const double p[3], const double x[3], const double y[3],
							  const double matrix[2][3]) {
	double uv[2];
	project_uv(p, x, y, matrix, uv);
	fprintf(f, " ( %.9g %.9g %.9g %.9g %.9g )", p[0], p[1], p[2], uv[0], uv[1]);
}

/* Lift a point along the region normal onto the fitting mesh. */
static void lift_point(const mesh_t *mesh, const region_t *r, const double n[3], double p[3]) {
	double best = HUGE_VAL;
	for (int i = 0; i < r->numFaces; ++i) {
		int face = r->faces[i];
		const int *idx = mesh->surface->indices + 3*(size_t)face;
		const double *a = mesh->points[idx[0]], *b = mesh->points[idx[1]], *c = mesh->points[idx[2]];
		const double *normal = mesh->facets[face].normal;
		double d[3], q[3];
		map_difference(a, p, d);
		double offset = map_dot(d, normal) / map_dot(n, normal);
		for (int k = 0; k < 3; ++k)
			q[k] = p[k] + offset*n[k];
		const double *v[3] = {a,b,c};
		int inside = 1;
		for (int k = 0; k < 3; ++k) {
			double edge[3], side[3];
			map_difference(v[(k+1)%3], v[k], edge);
			map_difference(q, v[k], d);
			map_cross(edge, d, side);
			if (map_dot(side, normal) > 1e-6)
				inside = 0;
		}
		if (inside && fabs(offset) < fabs(best))
			best = offset;
	}
	if (isfinite(best))
		for (int k = 0; k < 3; ++k)
			p[k] += best*n[k];
}

static void write_patch(FILE *f, const mesh_t *mesh, const region_t *r, const double n[3],
						const double x[3], const double y[3], const double matrix[2][3], const char *shader) {
	if (r->size == 3 || (r->size == 4 && fits_outline(mesh, r->sides, r->size, n, 0))) {
		const double *a = mesh->points[r->sides[0].vertex];
		const double *b = mesh->points[r->sides[1].vertex];
		const double *c = mesh->points[r->sides[2].vertex];
		const double *d = mesh->points[r->sides[r->size-1].vertex];
		fprintf(f, "{\npatchDef2\n{\n%s\n( 3 3 0 0 0 )\n(\n", shader);
		for (int i = 0; i < 3; ++i) {
			double u = 0.5*i;
			fputs("(", f);
			for (int j = 0; j < 3; ++j) {
				double v = 0.5*j, p[3];
				for (int k = 0; k < 3; ++k)
					p[k] = (1-u)*((1-v)*a[k]+v*b[k]) + u*((1-v)*d[k]+v*c[k]);
				if (i == 1 && j == 1 && r->size == 4) {
					double lifted[3];
					memcpy(lifted,p,sizeof(lifted));
					lift_point(mesh,r,n,lifted);
					for (int k = 0; k < 3; ++k)
						p[k] += 4.0*(lifted[k]-p[k]);
				}
				write_patch_point(f, p, x, y, matrix);
			}
			fputs(" )\n", f);
		}
		fputs(")\n}\n}\n", f);
		return;
	}
	double center[3] = {0};
	for (int i = 0; i < r->size; ++i)
		for (int k = 0; k < 3; ++k)
			center[k] += mesh->points[r->sides[i].vertex][k] / r->size;
	lift_point(mesh, r, n, center);
	fprintf(f, "{\npatchDef2\n{\n%s\n( %d 3 0 0 0 )\n(\n", shader, r->size*2 + 1);
	for (int i = 0; i <= 2*r->size; ++i) {
		const border_t *edge = &r->sides[(i/2) % r->size];
		const double *a = mesh->points[edge->vertex], *b = mesh->points[edge->other];
		double boundary[3], handle[3], sample[3];
		for (int k = 0; k < 3; ++k) {
			boundary[k] = i%2 ? (a[k]+b[k])*0.5 : a[k];
			sample[k] = (center[k]+boundary[k])*0.5;
		}
		lift_point(mesh, r, n, sample);
		for (int k = 0; k < 3; ++k)
			handle[k] = 2.0*sample[k] - (center[k]+boundary[k])*0.5;
		fputs("(", f);
		write_patch_point(f, center, x, y, matrix);
		write_patch_point(f, handle, x, y, matrix);
		write_patch_point(f, boundary, x, y, matrix);
		fputs(" )\n", f);
	}
	fputs(")\n}\n}\n", f);
}

static int write_region(FILE *f, const mesh_t *mesh, const region_t *r, const char *shader,
						mc_map_bake *bake, int solid) {
	const int *idx = mesh->surface->indices + 3*(size_t)r->faces[0];
	const double *n = mesh->facets[r->faces[0]].normal;
	double p[3][3], uv[3][2], x[3], y[3];
	mc_map_texture_basis(n, x, y);
	for (int i = 0; i < 3; ++i) {
		memcpy(p[i], mesh->points[idx[i]], sizeof(p[i]));
		get_uv(mesh->surface, idx[i], uv[i]);
	}
	double box[2][2] = {{HUGE_VAL, HUGE_VAL}, {-HUGE_VAL, -HUGE_VAL}};
	for (int i = 0; i < r->size; ++i) {
		const double *v = mesh->points[r->sides[i].vertex];
		double projection[2] = {map_dot(v,x), map_dot(v,y)};
		for (int k = 0; k < 2; ++k) {
			box[0][k] = fmin(box[0][k], projection[k]);
			box[1][k] = fmax(box[1][k], projection[k]);
		}
	}
	double fallback[2][3];
	const double (*matrix)[3] = fallback;
	face_matrix(p, n, uv, fallback);
	if (bake && mc_map_bake_region(bake, p[0], n, x, y, box, &matrix, &shader) != 0)
		return -1;
	if (r->patch && !solid) {
		write_patch(f, mesh, r, n, x, y, matrix, shader);
		return 0;
	}
	if (!solid)
		fputs("{\nbrushDef\n{\n", f);
	mc_map_write_face(f, p[0], p[1], p[2], matrix, shader);
	if (solid)
		return 0;

	double d = map_dot(p[0], n);
	double back[3][3];
	for (int i = 0; i < 3; ++i)
		for (int k = 0; k < 3; ++k)
			back[i][k] = p[i][k] - n[k]*MAP_BRUSH_DEPTH;
	mc_map_write_face(f, back[0], back[2], back[1], default_matrix, "common/caulk");
	for (int i = 0; i < r->size; ++i) {
		const double *a = mesh->points[r->sides[i].vertex], *b = mesh->points[r->sides[i].other];
		double qa[3], qb[3], depth[3];
		double da = map_dot(a,n) - d, db = map_dot(b,n) - d;
		for (int k = 0; k < 3; ++k) {
			qa[k] = a[k] - da*n[k];
			qb[k] = b[k] - db*n[k];
			depth[k] = qa[k] - MAP_BRUSH_DEPTH*n[k];
		}
		mc_map_write_face(f, qa, depth, qb, default_matrix, "common/caulk");
	}
	fputs("}\n}\n", f);
	return 0;
}

static int write_surface(FILE *f, const mc_surface_t *s, double scale, double diameter, const char *shader,
						 mc_map_bake *bake, size_t *brushes, size_t *patches) {
	mesh_t mesh = {.surface = s, .plane_error = diameter*0.003, .curve_error = diameter*0.025};
	mesh.points = mc_malloc((size_t)s->numVerts * sizeof(*mesh.points));
	mesh.facets = mc_calloc((size_t)s->numTris, sizeof(*mesh.facets));
	mesh.used = mc_calloc((size_t)s->numTris, sizeof(*mesh.used));
	seed_t *seeds = mc_malloc((size_t)s->numTris * sizeof(*seeds));
	region_t *regions = mc_malloc((size_t)s->numTris * sizeof(*regions));
	for (int i = 0; i < s->numVerts; ++i)
		for (int k = 0; k < 3; ++k)
			mesh.points[i][k] = s->xyz[3*(size_t)i+k]*scale;
	build_facets(&mesh, seeds);
	int count = 0;
	for (int i = 0; i < s->numTris && seeds[i].area > 1e-8; ++i) {
		int seed = seeds[i].face;
		if (mesh.used[seed])
			continue;
		region_t r = fit_region(&mesh, seed, 0);
		if (r.numFaces > 1)
			regions[count++] = r;
		else
			mesh.used[seed] = 0;
	}
	int planar = count;
	for (int i = 0; i < s->numTris && seeds[i].area > 1e-8; ++i) {
		int seed = seeds[i].face;
		if (!mesh.used[seed])
			regions[count++] = fit_region(&mesh, seed, 1);
	}
	int solid = fits_solid(&mesh, regions, count);
	if (solid)
		fputs("{\nbrushDef\n{\n", f);
	int rc = 0;
	for (int i = 0; i < count && rc == 0; ++i)
		rc = write_region(f, &mesh, &regions[i], shader, bake, solid);
	if (solid)
		fputs("}\n}\n", f);
	*brushes += solid ? 1 : (size_t)planar;
	if (!solid)
		*patches += (size_t)(count-planar);
	free(regions);
	free(seeds);
	free(mesh.used);
	free(mesh.facets);
	free(mesh.points);
	return rc;
}

static int fitting_mesh(const mc_model_t *model, mc_model_t *fit, float ratio, size_t triangles,
						const char (*images)[MC_MAX_PATH]) {
	mc_model_init(fit);
	mc_model_add_frame(fit);
	for (int i = 0; i < model->numSurfaces; ++i) {
		const mc_surface_t *src = &model->surfaces[i];
		mc_surface_t *dst = mc_model_add_surface(fit);
		dst->lod = src->lod;
		if (src->lod != 0 || !src->numTris)
			continue;
		mc_q_strncpy(dst->name, src->name, sizeof(dst->name));
		dst->numVerts = src->numVerts;
		dst->numTris = src->numTris;
		size_t pos = (size_t)dst->numVerts * 3 * sizeof(float);
		size_t ind = (size_t)dst->numTris * 3 * sizeof(int);
		dst->xyz = mc_malloc(pos);
		dst->indices = mc_malloc(ind);
		memcpy(dst->xyz, src->xyz, pos);
		memcpy(dst->indices, src->indices, ind);
		if (src->st && !images[i][0]) {
			size_t uv = (size_t)dst->numVerts * 2 * sizeof(float);
			dst->st = mc_malloc(uv);
			memcpy(dst->st, src->st, uv);
		}
	}
	if (ratio < 0.0f)
		ratio = (float)fmin(1.0, MAP_FIT_TRIANGLES/(double)triangles);
	return mc_decimate_map(fit, ratio);
}

int mc_save_map_with_options(const char *path, const mc_model_t *m, double scale, float ratio,
							 const char *const *asset_roots) {
	size_t triangles;
	if (mc_map_check_geometry(m, scale, &triangles) != 0)
		return -1;
	char dir[MC_MAX_PATH] = "", prefix[MC_MAX_QPATH] = "";
	char (*images)[MC_MAX_PATH] = mc_calloc((size_t)m->numSurfaces, sizeof(*images));
	for (int i = 0; i < m->numSurfaces; ++i) {
		const mc_surface_t *s = &m->surfaces[i];
		if (s->lod || !s->numTris || !s->st || !s->texture[0])
			continue;
		if (!dir[0] && mc_map_texture_directory(path,dir,prefix) != 0)
			break;
		size_t len = strlen(prefix);
		if (!strncmp(s->texture,prefix,len) && s->texture[len] == '/')
			mc_join_path(images[i],sizeof(images[i]),dir,mc_basename(s->texture));
		else
			mc_find_texture_file(s->texture,asset_roots,images[i],sizeof(images[i]));
	}
	mc_model_t fit;
	if (fitting_mesh(m, &fit, ratio, triangles, images) != 0) {
		free(images);
		mc_model_free(&fit);
		return -1;
	}
	double min[3] = {HUGE_VAL,HUGE_VAL,HUGE_VAL}, max[3] = {-HUGE_VAL,-HUGE_VAL,-HUGE_VAL};
	for (int i = 0; i < fit.numSurfaces; ++i) {
		const mc_surface_t *s = &fit.surfaces[i];
		for (int j = 0; j < s->numVerts; ++j)
			for (int k = 0; k < 3; ++k) {
				double p = s->xyz[3*(size_t)j+k]*scale;
				min[k] = fmin(min[k],p);
				max[k] = fmax(max[k],p);
			}
	}
	double diameter = fmax(max[0]-min[0], fmax(max[1]-min[1], max[2]-min[2]));
	FILE *f = fopen(path, "wb");
	if (!f) {
		MC_ERR("map: cannot open '%s' for writing\n", path);
		mc_model_free(&fit);
		free(images);
		return -1;
	}
	fputs("{\n\"classname\" \"worldspawn\"\n", f);
	size_t brushes = 0, patches = 0;
	int rc = 0;
	for (int i = 0; i < fit.numSurfaces && rc == 0; ++i) {
		if (!fit.surfaces[i].numTris)
			continue;
		const mc_surface_t *source = &m->surfaces[i];
		char shader[MC_MAX_QPATH];
		mc_map_shader(source, shader);
		mc_map_bake *bake = NULL;
		if (images[i][0]) {
			bake = mc_map_bake_create(source, scale, images[i], dir, prefix, i);
			if (!bake) {
				rc = -1;
				break;
			}
		}
		rc = write_surface(f, &fit.surfaces[i], scale, diameter, shader, bake, &brushes, &patches);
		if (mc_map_bake_finish(bake) != 0)
			rc = -1;
	}
	fputs("}\n", f);
	if (ferror(f))
		rc = -1;
	if (fclose(f) != 0)
		rc = -1;
	mc_model_free(&fit);
	free(images);
	if (!brushes && !patches) {
		MC_ERR("map: no nondegenerate triangles to fit\n");
		return -1;
	}
	MC_LOG("map: fitted %zu brushes and %zu patches from %zu source triangles\n", brushes, patches, triangles);
	return rc;
}

int mc_save_map(const char *path, const mc_model_t *m, double scale) {
	return mc_save_map_with_options(path, m, scale, -1.0f, NULL);
}
