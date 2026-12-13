#ifndef TEST_SURFACE_ERROR_H
#define TEST_SURFACE_ERROR_H

static double dot3(const double a[3], const double b[3]) {
	return a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
}

static double triangle_distance2(const double p[3], const float *const v[3]) {
	double ab[3], ac[3], ap[3];
	for (int k = 0; k < 3; ++k) {
		ab[k] = (double)v[1][k] - v[0][k];
		ac[k] = (double)v[2][k] - v[0][k];
		ap[k] = p[k] - v[0][k];
	}
	double aa = dot3(ab, ab), bb = dot3(ac, ac), abac = dot3(ab, ac);
	double det = aa*bb - abac*abac;
	if (det > 0) {
		double a = dot3(ap, ab), b = dot3(ap, ac);
		double u = (a*bb - b*abac)/det, w = (b*aa - a*abac)/det;
		if (u >= 0 && w >= 0 && u+w <= 1) {
			double d[3];
			for (int k = 0; k < 3; ++k)
				d[k] = ap[k] - u*ab[k] - w*ac[k];
			return dot3(d, d);
		}
	}
	double best = INFINITY;
	for (int e = 0; e < 3; ++e) {
		double edge[3], d[3];
		for (int k = 0; k < 3; ++k) {
			edge[k] = (double)v[(e+1)%3][k] - v[e][k];
			d[k] = p[k] - v[e][k];
		}
		double length2 = dot3(edge, edge);
		double t = length2 > 0 ? fmax(0, fmin(1, dot3(d, edge)/length2)) : 0;
		for (int k = 0; k < 3; ++k)
			d[k] -= t*edge[k];
		best = fmin(best, dot3(d, d));
	}
	return best;
}

static double sampled_surface_error(const mc_surface_t *from, const mc_surface_t *to) {
	/* shortcut: sparse samples and exhaustive queries for tiny fixtures, use a BVH for large meshes. */
	const double weights[][3] = {
		{1,0,0}, {0,1,0}, {0,0,1}, {0.5,0.5,0}, {0,0.5,0.5}, {0.5,0,0.5},
		{1.0/3,1.0/3,1.0/3}
	};
	if (!from->numTris || !to->numTris)
		return INFINITY;
	double worst = 0;
	for (int i = 0; i < from->numTris; ++i) {
		const int *face = from->indices + 3*i;
		for (size_t sample = 0; sample < sizeof(weights)/sizeof(weights[0]); ++sample) {
			double p[3];
			for (int k = 0; k < 3; ++k) {
				p[k] = 0;
				for (int j = 0; j < 3; ++j)
					p[k] += weights[sample][j] * from->xyz[3*face[j]+k];
			}
			double best = INFINITY;
			for (int t = 0; t < to->numTris; ++t) {
				const int *idx = to->indices + 3*t;
				const float *v[3] = {to->xyz + 3*idx[0], to->xyz + 3*idx[1], to->xyz + 3*idx[2]};
				best = fmin(best, triangle_distance2(p, v));
			}
			worst = fmax(worst, best);
		}
	}
	return sqrt(worst);
}

static int check_surface_error(const mc_surface_t *a, const mc_surface_t *b, double limit) {
	double ab = sampled_surface_error(a, b), ba = sampled_surface_error(b, a);
	printf("  [surface error] %s original->result=%.6f result->original=%.6f limit=%.6f\n",
		   ab <= limit && ba <= limit ? "OK" : "FAIL", ab, ba, limit);
	return !(ab <= limit && ba <= limit);
}

#endif
