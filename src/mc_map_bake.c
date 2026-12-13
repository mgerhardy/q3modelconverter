/* Reproject the source base color into each fitted region's texture plane. */

#include "mc_map_local.h"

#define BAKE_TILE 64
#define BAKE_PAD 4
#define BAKE_SIZE 1024
#define BAKE_COLUMNS (BAKE_SIZE / BAKE_TILE)
#define BAKE_PAGE_TILES (BAKE_COLUMNS * BAKE_COLUMNS)

typedef struct {
	float low[3], high[3];
	int face;
} bake_triangle_t;

typedef struct {
	float low[3], high[3];
	int first, count, right;
} bake_node_t;

struct mc_map_bake {
	const mc_surface_t *source;
	float (*points)[3];
	bake_triangle_t *triangles;
	bake_node_t *nodes;
	int node_count;
	unsigned char *image, *atlas;
	int width, height, tile, page, surface;
	char directory[MC_MAX_PATH], prefix[MC_MAX_QPATH], shader[MC_MAX_QPATH];
	double uv[2][3];
};

static int build_node(mc_map_bake *bake, int first, int count) {
	int index = bake->node_count++;
	bake_node_t *node = &bake->nodes[index];
	node->first = first;
	node->count = count;
	for (int k = 0; k < 3; ++k) {
		node->low[k] = INFINITY;
		node->high[k] = -INFINITY;
	}
	bake_triangle_t *triangles = bake->triangles + first;
	for (int i = 0; i < count; ++i)
		for (int k = 0; k < 3; ++k) {
			node->low[k] = fminf(node->low[k], triangles[i].low[k]);
			node->high[k] = fmaxf(node->high[k], triangles[i].high[k]);
		}
	if (count <= 8)
		return index;

	int axis = 0;
	for (int k = 1; k < 3; ++k)
		if (node->high[k] - node->low[k] > node->high[axis] - node->low[axis])
			axis = k;
	float middle = node->low[axis] + node->high[axis];
	int left = 0, right = count;
	while (left < right) {
		if (triangles[left].low[axis] + triangles[left].high[axis] < middle) {
			++left;
		} else {
			bake_triangle_t swap = triangles[left];
			triangles[left] = triangles[--right];
			triangles[right] = swap;
		}
	}
	if (left <= count/16 || count-left <= count/16)
		left = count/2;
	node->count = 0;
	build_node(bake, first, left);
	node->right = build_node(bake, first+left, count-left);
	return index;
}

mc_map_bake *mc_map_bake_create(const mc_surface_t *surface, double scale, const char *image,
							   const char *directory, const char *shader_prefix, int surface_index) {
	int width = 0, height = 0;
	unsigned char *rgb = image ? mc_image_read_rgb(image, &width, &height) : NULL;
	if (image && !rgb) {
		MC_ERR("map: cannot decode base color '%s'\n", image);
		return NULL;
	}
	mc_map_bake *bake = mc_calloc(1, sizeof(*bake));
	bake->source = surface;
	bake->image = rgb;
	bake->width = width;
	bake->height = height;
	bake->surface = surface_index;
	mc_q_strncpy(bake->directory, directory, sizeof(bake->directory));
	mc_q_strncpy(bake->prefix, shader_prefix+9, sizeof(bake->prefix));
	if (rgb)
		bake->atlas = mc_calloc((size_t)BAKE_SIZE * BAKE_SIZE, 3);
	bake->points = mc_malloc((size_t)surface->numVerts * sizeof(*bake->points));
	bake->triangles = mc_malloc((size_t)surface->numTris * sizeof(*bake->triangles));
	bake->nodes = mc_malloc((size_t)surface->numTris * 2 * sizeof(*bake->nodes));
	for (int i = 0; i < surface->numVerts; ++i)
		for (int k = 0; k < 3; ++k)
			bake->points[i][k] = (float)(surface->xyz[3*(size_t)i+k]*scale);
	for (int i = 0; i < surface->numTris; ++i) {
		bake_triangle_t *t = &bake->triangles[i];
		t->face = i;
		const int *v = surface->indices + 3*(size_t)i;
		for (int k = 0; k < 3; ++k) {
			float a = bake->points[v[0]][k], b = bake->points[v[1]][k], c = bake->points[v[2]][k];
			t->low[k] = fminf(a, fminf(b,c)) - 1e-4f;
			t->high[k] = fmaxf(a, fmaxf(b,c)) + 1e-4f;
		}
	}
	build_node(bake, 0, surface->numTris);
	return bake;
}

typedef struct {
	double p[3], n[3], inverse[3], dist, u, v;
	int face;
} ray_t;

static void intersect_triangle(const mc_map_bake *bake, const bake_triangle_t *triangle, ray_t *ray) {
	const int *indices = bake->source->indices + (size_t)triangle->face*3;
	const float *a = bake->points[indices[0]], *b = bake->points[indices[1]], *c = bake->points[indices[2]];
	double ab[3], ac[3], pa[3], h[3], q[3];
	for (int k = 0; k < 3; ++k) {
		ab[k] = (double)b[k]-a[k];
		ac[k] = (double)c[k]-a[k];
		pa[k] = ray->p[k]-a[k];
	}
	map_cross(ray->n, ac, h);
	double det = map_dot(ab,h);
	if (det <= 1e-10)
		return;
	double u = map_dot(pa,h)/det;
	if (u < -1e-7 || u > 1.0000001)
		return;
	map_cross(pa,ab,q);
	double v = map_dot(ray->n,q)/det;
	if (v < -1e-7 || u+v > 1.0000001)
		return;
	double t = fabs(map_dot(ac,q)/det);
	if (t < ray->dist) {
		ray->dist = t;
		ray->face = triangle->face;
		ray->u = u;
		ray->v = v;
	}
}

static void intersect_node(const mc_map_bake *bake, int index, ray_t *ray) {
	const bake_node_t *node = &bake->nodes[index];
	double low = -ray->dist, high = ray->dist;
	for (int k = 0; k < 3; ++k) {
		if (fabs(ray->n[k]) < 1e-10) {
			if (ray->p[k] < node->low[k] || ray->p[k] > node->high[k])
				return;
		} else {
			double a = (node->low[k]-ray->p[k])*ray->inverse[k];
			double b = (node->high[k]-ray->p[k])*ray->inverse[k];
			low = fmax(low,fmin(a,b));
			high = fmin(high,fmax(a,b));
			if (low > high)
				return;
		}
	}
	if (node->count) {
		for (int i = 0; i < node->count; ++i)
			intersect_triangle(bake, &bake->triangles[node->first+i], ray);
	} else {
		intersect_node(bake, index+1, ray);
		intersect_node(bake, node->right, ray);
	}
}

static void hit_color(const mc_map_bake *bake, const ray_t *ray, unsigned char rgb[3]) {
	double uv[2];
	const int *v = bake->source->indices + (size_t)ray->face*3;
	const float *st = bake->source->st;
	for (int k = 0; k < 2; ++k) {
		double x = (1.0-ray->u-ray->v)*st[2*(size_t)v[0]+k] + ray->u*st[2*(size_t)v[1]+k] +
				   ray->v*st[2*(size_t)v[2]+k];
		uv[k] = isfinite(x) ? x-floor(x) : 0.0;
	}
	int x = (int)(uv[0]*bake->width);
	int y = (int)(uv[1]*bake->height);
	memcpy(rgb, &bake->image[3*((size_t)y*bake->width+x)], 3);
}

static int sample_color(const mc_map_bake *bake, ray_t *ray, unsigned char rgb[3]) {
	intersect_node(bake, 0, ray);
	if (ray->face < 0)
		return 0;
	hit_color(bake, ray, rgb);
	return 1;
}

int mc_map_bake_probe(const mc_map_bake *bake, const double point[3], const double outward[3],
					  double distance, double hit[3], double normal[3], unsigned char rgb[3]) {
	ray_t ray = {.dist = distance, .face = -1};
	for (int k = 0; k < 3; ++k) {
		ray.p[k] = point[k];
		ray.n[k] = outward[k];
		ray.inverse[k] = fabs(outward[k]) < 1e-10 ? 0.0 : 1.0/outward[k];
	}
	intersect_node(bake, 0, &ray);
	if (ray.face < 0)
		return 0;
	const int *v = bake->source->indices + (size_t)ray.face*3;
	double ab[3], ac[3];
	for (int k = 0; k < 3; ++k) {
		const double a = bake->points[v[0]][k];
		ab[k] = bake->points[v[1]][k] - a;
		ac[k] = bake->points[v[2]][k] - a;
		hit[k] = a + ray.u*ab[k] + ray.v*ac[k];
	}
	map_cross(ac, ab, normal);
	double length = sqrt(map_dot(normal, normal));
	if (length > 0)
		for (int k = 0; k < 3; ++k)
			normal[k] /= length;
	if (rgb && bake->image)
		hit_color(bake, &ray, rgb);
	return 1;
}

static int write_page(mc_map_bake *bake) {
	if (!bake->tile)
		return 0;
	char name[40], path[MC_MAX_PATH];
	snprintf(name, sizeof(name), "b%d_%d.png", bake->surface, bake->page);
	mc_join_path(path, sizeof(path), bake->directory, name);
	return mc_image_write_rgb(path, bake->atlas, BAKE_SIZE, BAKE_SIZE);
}

int mc_map_bake_region(mc_map_bake *bake, const double origin[3], const double n[3], const double x[3],
					   const double y[3], const double box[2][2], const double (**uv)[3], const char **shader) {
	if (bake->tile == BAKE_PAGE_TILES) {
		if (write_page(bake) != 0)
			return -1;
		++bake->page;
		bake->tile = 0;
		memset(bake->atlas, 0, (size_t)BAKE_SIZE * BAKE_SIZE * 3);
	}
	int tx = (bake->tile%BAKE_COLUMNS)*BAKE_TILE;
	int ty = (bake->tile/BAKE_COLUMNS)*BAKE_TILE;
	++bake->tile;
	double width = box[1][0]-box[0][0], height = box[1][1]-box[0][1];
	double span[2] = {fmax(width,1e-9),fmax(height,1e-9)};
	const double work = BAKE_TILE-2*BAKE_PAD;
	double normalDistance = map_dot(n,origin);
	double depth = fmax(4.0, 0.5*fmax(width,height));
	unsigned char sample[BAKE_TILE*BAKE_TILE][3] = {{0}};
	unsigned char found[BAKE_TILE*BAKE_TILE] = {0};
	int queue[BAKE_TILE*BAKE_TILE], count = 0;
	ray_t ray = {0};
	for (int k = 0; k < 3; ++k) {
		ray.n[k] = n[k];
		ray.inverse[k] = fabs(n[k]) < 1e-10 ? 0.0 : 1.0/n[k];
	}
	for (int j = BAKE_PAD; j < BAKE_TILE-BAKE_PAD; ++j) {
		double t = box[0][1] + (j-BAKE_PAD+0.5)/work*span[1];
		for (int i = BAKE_PAD; i < BAKE_TILE-BAKE_PAD; ++i) {
			double s = box[0][0] + (i-BAKE_PAD+0.5)/work*span[0];
			ray.face = -1;
			ray.dist = depth;
			for (int k = 0; k < 3; ++k)
				ray.p[k] = normalDistance*n[k] + s*x[k] + t*y[k];
			int p = j*BAKE_TILE+i;
			if (sample_color(bake,&ray,sample[p])) {
				found[p] = 1;
				queue[count++] = p;
			}
		}
	}
	/* Extend valid texels into the padding so lightmap/compiler resampling has no black fringe. */
	for (int i = 0; i < count; ++i) {
		int p = queue[i];
		int neighbors[4] = {p%BAKE_TILE ? p-1 : -1, p%BAKE_TILE < BAKE_TILE-1 ? p+1 : -1,
							p >= BAKE_TILE ? p-BAKE_TILE : -1,
							p < BAKE_TILE*(BAKE_TILE-1) ? p+BAKE_TILE : -1};
		for (int k = 0; k < 4; ++k) {
			int q = neighbors[k];
			if (q >= 0 && !found[q]) {
				memcpy(sample[q],sample[p],3);
				found[q] = 1;
				queue[count++] = q;
			}
		}
	}
	if (!count) {
		--bake->tile;
		return 0;
	}
	for (int j = 0; j < BAKE_TILE; ++j)
		memcpy(bake->atlas+3*((size_t)(ty+j)*BAKE_SIZE+tx), sample[j*BAKE_TILE], BAKE_TILE*3);
	bake->uv[0][0] = work/(BAKE_SIZE*span[0]);
	bake->uv[0][2] = (tx+BAKE_PAD)/(double)BAKE_SIZE - bake->uv[0][0]*box[0][0];
	bake->uv[1][1] = work/(BAKE_SIZE*span[1]);
	bake->uv[1][2] = (ty+BAKE_PAD)/(double)BAKE_SIZE - bake->uv[1][1]*box[0][1];
	snprintf(bake->shader, sizeof(bake->shader), "%s/b%d_%d", bake->prefix,bake->surface,bake->page);
	*uv = bake->uv;
	*shader = bake->shader;
	return 0;
}

int mc_map_bake_finish(mc_map_bake *bake) {
	if (!bake)
		return 0;
	int rc = write_page(bake);
	free(bake->nodes);
	free(bake->triangles);
	free(bake->points);
	free(bake->image);
	free(bake->atlas);
	free(bake);
	return rc;
}
