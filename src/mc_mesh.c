/* Frame-zero geometric topology, independent of UV and normal index splits. */
#include "mc_common.h"

#include <limits.h>

typedef struct {
	float p[3];
	size_t vertex;
} point_t;

typedef struct {
	size_t a, b, corner;
	int reversed;
} edge_t;

typedef struct {
	float value;
	size_t id;
} boundary_point_t;

typedef struct {
	double t;
	size_t id;
} edge_point_t;

typedef struct {
	size_t first, count;
} splits_t;

typedef struct {
	float p[3], n[3], uv[2];
} vertex_t;

static int compare_pos(const float a[3], const float b[3]) {
	for (int k = 0; k < 3; ++k)
		if (a[k] != b[k])
			return (a[k] > b[k]) - (a[k] < b[k]);
	return 0;
}

static int compare_point(const void *p, const void *q) {
	return compare_pos(((const point_t *)p)->p,((const point_t *)q)->p);
}

static int compare_edge(const void *p, const void *q) {
	const edge_t *a = p, *b = q;
	if (a->a != b->a)
		return a->a < b->a ? -1 : 1;
	return (a->b > b->b) - (a->b < b->b);
}

static int compare_axis(const void *p, const void *q) {
	float a = ((const boundary_point_t *)p)->value, b = ((const boundary_point_t *)q)->value;
	return (a > b) - (a < b);
}

static int compare_t(const void *p, const void *q) {
	double a = ((const edge_point_t *)p)->t, b = ((const edge_point_t *)q)->t;
	return (a > b) - (a < b);
}

static edge_t edge_key(size_t a, size_t b, size_t corner) {
	return a < b ? (edge_t){a,b,corner,0} : (edge_t){b,a,corner,1};
}

static int zero_area(const float a[3], const float b[3], const float c[3]) {
	double ab[3], ac[3];
	for (int k = 0; k < 3; ++k) {
		ab[k] = (double)b[k]-a[k];
		ac[k] = (double)c[k]-a[k];
	}
	return ab[0]*ac[1] == ab[1]*ac[0] && ab[1]*ac[2] == ab[2]*ac[1] && ab[2]*ac[0] == ab[0]*ac[2];
}

static int directed_boundary(const edge_t *open, size_t count, size_t a, size_t b) {
	edge_t probe = edge_key(a,b,0);
	const edge_t *e = bsearch(&probe,open,count,sizeof(*open),compare_edge);
	return e && e->reversed == probe.reversed;
}

static size_t lower_bound(const boundary_point_t *points, size_t count, double value) {
	size_t first = 0;
	while (first < count) {
		size_t middle = first+(count-first)/2;
		if (points[middle].value < value)
			first = middle+1;
		else
			count = middle;
	}
	return first;
}

/* Subdivide only if opposite boundary segments cover the entire edge. */
static size_t find_splits(const edge_t *open, size_t count, const edge_t *e, const point_t *points,
						  boundary_point_t *const sorted[3], size_t num_boundary, double tolerance,
						  edge_point_t *on_edge) {
	const size_t from = e->reversed ? e->b : e->a, to = e->reversed ? e->a : e->b;
	const float *a = points[from].p, *b = points[to].p;
	double delta[3], length_sq = 0;
	int axis = 0;
	for (int k = 0; k < 3; ++k) {
		delta[k] = (double)b[k]-a[k];
		length_sq += delta[k]*delta[k];
		if (fabs(delta[k]) > fabs(delta[axis]))
			axis = k;
	}
	double margin = tolerance/sqrt(length_sq);
	if (margin >= .5)
		return 0;
	size_t found = 0;
	const boundary_point_t *by_axis = sorted[axis];
	double end = fmax(a[axis],b[axis])+tolerance;
	for (size_t j = lower_bound(by_axis,num_boundary,fmin(a[axis],b[axis])-tolerance);
		 j < num_boundary && by_axis[j].value <= end; ++j) {
		size_t id = by_axis[j].id;
		if (id == from || id == to)
			continue;
		const float *p = points[id].p;
		double t = 0;
		for (int k = 0; k < 3; ++k)
			t += (p[k]-(double)a[k])*delta[k];
		t /= length_sq;
		if (t <= margin || t >= 1-margin)
			continue;
		double distance_sq = 0;
		for (int k = 0; k < 3; ++k) {
			double d = p[k]-a[k]-t*delta[k];
			distance_sq += d*d;
		}
		if (distance_sq <= tolerance*tolerance)
			on_edge[found++] = (edge_point_t){t,id};
	}
	qsort(on_edge,found,sizeof(*on_edge),compare_t);
	size_t used = 0, prev = from;
	for (size_t j = 0; j < found; ++j) {
		if (directed_boundary(open,count,on_edge[j].id,prev)) {
			prev = on_edge[j].id;
			on_edge[used++] = on_edge[j];
		}
	}
	return used && directed_boundary(open,count,to,prev) ? used : 0;
}

static vertex_t interpolate(const mc_surface_t *s, const int corners[3], const double weight[3]) {
	vertex_t v = {0};
	for (int i = 0; i < 3; ++i) {
		size_t idx = (size_t)corners[i];
		for (int k = 0; k < 3; ++k) {
			v.p[k] += s->xyz[3*idx+k]*weight[i];
			if (s->normal)
				v.n[k] += s->normal[3*idx+k]*weight[i];
		}
		for (int k = 0; s->st && k < 2; ++k)
			v.uv[k] += s->st[2*idx+k]*weight[i];
	}
	double len = hypot(hypot(v.n[0],v.n[1]),v.n[2]);
	if (len > 0)
		for (int k = 0; k < 3; ++k)
			v.n[k] /= len;
	return v;
}

static void set_vertex(mc_surface_t *s, int i, const vertex_t *v) {
	memcpy(s->xyz+3*(size_t)i,v->p,sizeof(v->p));
	memcpy(s->normal+3*(size_t)i,v->n,sizeof(v->n));
	memcpy(s->st+2*(size_t)i,v->uv,sizeof(v->uv));
}

static int apply_splits(mc_surface_t *s, const splits_t *edges, const edge_point_t *cuts, const point_t *points) {
	size_t extra_verts = 0, extra_tris = 0;
	for (int i = 0; i < s->numTris; ++i) {
		const splits_t *split = edges+3*(size_t)i;
		size_t cuts_total = split[0].count+split[1].count+split[2].count;
		if (!cuts_total)
			continue;
		extra_tris += cuts_total;
		extra_verts += cuts_total;
		if ((split[0].count != 0)+(split[1].count != 0)+(split[2].count != 0) > 1) {
			extra_verts++;
			extra_tris += 2;
		}
	}
	if (!extra_verts)
		return 0;
	if (extra_verts > (size_t)(INT_MAX-s->numVerts) || extra_tris > (size_t)(INT_MAX-s->numTris))
		return -1;
	mc_surface_t rebuilt = {0};
	mc_surface_alloc(&rebuilt,s->numVerts+(int)extra_verts,s->numTris+(int)extra_tris,1);
	memcpy(rebuilt.xyz,s->xyz,(size_t)s->numVerts*3*sizeof(float));
	if (s->normal)
		memcpy(rebuilt.normal,s->normal,(size_t)s->numVerts*3*sizeof(float));
	if (s->st)
		memcpy(rebuilt.st,s->st,(size_t)s->numVerts*2*sizeof(float));
	int vertex = s->numVerts;
	int *out = rebuilt.indices;
	for (int i = 0; i < s->numTris; ++i) {
		const int *corners = s->indices+3*(size_t)i;
		const splits_t *split = edges+3*(size_t)i;
		int sides = (split[0].count != 0)+(split[1].count != 0)+(split[2].count != 0);
		if (!sides) {
			memcpy(out,corners,3*sizeof(int));
			out += 3;
			continue;
		}
		int hub = -1;
		if (sides > 1) {
			vertex_t v = interpolate(s,corners,(double[3]){1./3,1./3,1./3});
			hub = vertex++;
			set_vertex(&rebuilt,hub,&v);
		}
		for (int k = 0; k < 3; ++k) {
			if (sides == 1 && !split[k].count)
				continue;
			int next = (k+1)%3, previous = corners[k];
			for (size_t j = 0; j <= split[k].count; ++j) {
				int end = corners[next];
				if (j < split[k].count) {
					const edge_point_t *cut = &cuts[split[k].first+j];
					double w[3] = {0};
					w[k] = 1-cut->t;
					w[next] = cut->t;
					vertex_t v = interpolate(s,corners,w);
					memcpy(v.p,points[cut->id].p,sizeof(v.p));
					end = vertex++;
					set_vertex(&rebuilt,end,&v);
				}
				*out++ = previous;
				*out++ = end;
				*out++ = sides == 1 ? corners[(k+2)%3] : hub;
				previous = end;
			}
		}
	}
	free(s->xyz); free(s->normal); free(s->st); free(s->indices);
	s->xyz = rebuilt.xyz;
	s->normal = rebuilt.normal;
	s->st = rebuilt.st;
	s->indices = rebuilt.indices;
	s->numVerts = rebuilt.numVerts;
	s->numTris = rebuilt.numTris;
	return 0;
}

int mc_mesh_topology(mc_model_t *m, double tolerance, int repair, mc_mesh_stats_t *stats) {
	*stats = (mc_mesh_stats_t){0};
	if (!(tolerance > 0) || !isfinite(tolerance) || (repair && (m->numFrames != 1 || m->numJoints)))
		return -1;
	size_t nv = 0, nc = 0;
	for (int i = 0; i < m->numSurfaces; ++i) {
		const mc_surface_t *s = &m->surfaces[i];
		if (!s->lod && s->numTris) {
			if (!s->xyz || !s->indices || s->numTris < 0 || s->numVerts <= 0 ||
				(repair && (s->deform[0] || s->blendIndices || s->blendWeights)))
				return -1;
			nv += (size_t)s->numVerts;
			nc += (size_t)s->numTris*3;
		}
	}
	if (!nc)
		return 0;
	point_t *points = mc_malloc(nv*sizeof(*points));
	size_t *ids = mc_malloc(nv*sizeof(*ids));
	edge_t *edges = mc_malloc(nc*sizeof(*edges));
	size_t vertex_offset = 0, corner_offset = 0, ne = 0;
	int rc = -1;
	for (int i = 0; i < m->numSurfaces; ++i) {
		const mc_surface_t *s = &m->surfaces[i];
		if (s->lod || !s->numTris)
			continue;
		for (int v = 0; v < s->numVerts; ++v) {
			point_t *p = &points[vertex_offset];
			p->vertex = vertex_offset++;
			for (int k = 0; k < 3; ++k) {
				p->p[k] = s->xyz[3*(size_t)v+k];
				if (!isfinite(p->p[k]))
					goto done;
			}
		}
	}
	qsort(points,nv,sizeof(*points),compare_point);
	size_t unique = 0;
	for (size_t i = 0; i < nv; ++i) {
		if (!unique || compare_pos(points[i].p,points[unique-1].p))
			points[unique++] = points[i];
		ids[points[i].vertex] = unique-1;
	}
	vertex_offset = 0;
	for (int i = 0; i < m->numSurfaces; ++i) {
		const mc_surface_t *s = &m->surfaces[i];
		if (s->lod || !s->numTris)
			continue;
		for (int t = 0; t < s->numTris; ++t) {
			size_t v[3];
			for (int k = 0; k < 3; ++k) {
				int idx = s->indices[3*(size_t)t+k];
				if (idx < 0 || idx >= s->numVerts)
					goto done;
				v[k] = ids[vertex_offset+idx];
			}
			if (zero_area(points[v[0]].p,points[v[1]].p,points[v[2]].p)) {
				++stats->degenerate;
				continue;
			}
			for (int k = 0; k < 3; ++k)
				edges[ne++] = edge_key(v[k],v[(k+1)%3],corner_offset+3*(size_t)t+k);
		}
		vertex_offset += (size_t)s->numVerts;
		corner_offset += (size_t)s->numTris*3;
	}
	qsort(edges,ne,sizeof(*edges),compare_edge);
	size_t open = 0;
	for (size_t i = 0; i < ne;) {
		size_t j = i+1;
		while (j < ne && !compare_edge(&edges[i],&edges[j]))
			++j;
		if (j-i == 1)
			edges[open++] = edges[i];
		else if (j-i > 2)
			++stats->nonmanifold;
		else if (edges[i].reversed == edges[i+1].reversed)
			++stats->winding;
		i = j;
	}
	stats->boundary = open;
	rc = 0;
	if (!open)
		goto done;
	unsigned char *boundary = mc_calloc(unique,1);
	for (size_t i = 0; i < open; ++i)
		boundary[edges[i].a] = boundary[edges[i].b] = 1;
	boundary_point_t *sorted[3];
	size_t num_boundary = 0;
	for (size_t i = 0; i < unique; ++i)
		num_boundary += boundary[i];
	for (int k = 0; k < 3; ++k) {
		sorted[k] = mc_calloc(num_boundary,sizeof(*sorted[k]));
		size_t j = 0;
		for (size_t i = 0; i < unique; ++i) {
			if (!boundary[i])
				continue;
			sorted[k][j].value = points[i].p[k];
			sorted[k][j++].id = i;
		}
		qsort(sorted[k],num_boundary,sizeof(*sorted[k]),compare_axis);
	}
	free(boundary);
	edge_point_t *on_edge = mc_malloc(num_boundary*sizeof(*on_edge)), *cuts = NULL;
	splits_t *splits = repair ? mc_calloc(nc,sizeof(*splits)) : NULL;
	size_t total = 0, capacity = 0;
	for (size_t i = 0; i < open; ++i) {
		size_t count = find_splits(edges,open,&edges[i],points,sorted,num_boundary,tolerance,on_edge);
		if (!count)
			continue;
		++stats->junctions;
		if (!repair)
			continue;
		if (total+count > capacity) {
			capacity = 2*(total+count);
			cuts = mc_realloc(cuts,capacity*sizeof(*cuts));
		}
		splits[edges[i].corner] = (splits_t){total,count};
		memcpy(cuts+total,on_edge,count*sizeof(*cuts));
		total += count;
	}
	if (total) {
		corner_offset = 0;
		for (int i = 0; i < m->numSurfaces && !rc; ++i) {
			mc_surface_t *s = &m->surfaces[i];
			if (s->lod || !s->numTris)
				continue;
			size_t corners = (size_t)s->numTris*3;
			rc = apply_splits(s,splits+corner_offset,cuts,points);
			corner_offset += corners;
		}
	}
	for (int k = 0; k < 3; ++k)
		free(sorted[k]);
	free(splits);
	free(cuts);
	free(on_edge);
done:
	free(edges);
	free(ids);
	free(points);
	return rc;
}
