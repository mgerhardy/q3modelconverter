/* Fit native brushes and patches to a static prop and export its remainder as ASE. */
#include "mc_map_local.h"

#include <limits.h>

#define GRID 32
#define MAX_REGIONS 12
#define PATCH_POINTS 17

typedef struct {
	double lo[3], hi[3];
} box_t;

typedef struct {
	box_t box, cut;
	int axis, sign, width, height;
	double area, plane;
	double control[PATCH_POINTS][5][3];
	double frame[3][3], center[2], radius, zmin, zmax, start, extent;
} region_t;

typedef struct {
	int a, b, c, d, count;
} rect_t;

static double length3(const double p[3]) {
	return sqrt(map_dot(p, p));
}

static box_t surface_bounds(const mc_surface_t *s, double scale) {
	box_t b = {{HUGE_VAL,HUGE_VAL,HUGE_VAL},{-HUGE_VAL,-HUGE_VAL,-HUGE_VAL}};
	for (size_t j = 0; j < (size_t)s->numTris*3; ++j) {
		const float *p = s->xyz + 3*(size_t)s->indices[j];
		for (int k = 0; k < 3; ++k) {
			b.lo[k] = fmin(b.lo[k], p[k]*scale);
			b.hi[k] = fmax(b.hi[k], p[k]*scale);
		}
	}
	return b;
}

static rect_t largest_rectangle(const unsigned char mask[GRID][GRID]) {
	rect_t best = {0};
	for (int a = 0; a < GRID; ++a) {
		unsigned char valid[GRID];
		memset(valid, 1, sizeof(valid));
		for (int b = a; b < GRID; ++b) {
			int run = 0;
			for (int j = 0; j < GRID; ++j) {
				valid[j] &= mask[b][j];
				run = valid[j] ? run+1 : 0;
				int size = (b-a+1)*run;
				if (size > best.count)
					best = (rect_t){a,b,j-run+1,j,size};
			}
		}
	}
	return best;
}

static int component_area(const unsigned char mask[GRID][GRID], rect_t r) {
	unsigned char seen[GRID][GRID] = {{0}};
	int queue[GRID*GRID], n = 0;
	int a = (r.a+r.b)/2, b = (r.c+r.d)/2;
	queue[n++] = GRID*a+b;
	seen[a][b] = 1;
	const int step[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
	for (int i = 0; i < n; ++i) {
		for (int k = 0; k < 4; ++k) {
			int x = queue[i]/GRID+step[k][0], y = queue[i]%GRID+step[k][1];
			if (x >= 0 && x < GRID && y >= 0 && y < GRID && mask[x][y] && !seen[x][y]) {
				seen[x][y] = 1;
				queue[n++] = x*GRID+y;
			}
		}
	}
	return n;
}

static int largest_first(const void *p, const void *q) {
	double a = ((const region_t *)p)->area, b = ((const region_t *)q)->area;
	return (a < b) - (a > b);
}

static int fit_planes(const mc_map_bake *bake, const box_t *bounds, double tolerance, region_t *out) {
	int count = 0;
	for (int axis = 0; axis < 3; ++axis) for (int sign = -1; sign <= 1; sign += 2) {
		int u = (axis+1)%3, v = (axis+2)%3;
		double du = (bounds->hi[u]-bounds->lo[u])/(GRID-1);
		double dv = (bounds->hi[v]-bounds->lo[v])/(GRID-1);
		if (du <= 0 || dv <= 0)
			continue;
		double span = bounds->hi[axis]-bounds->lo[axis];
		double depth[GRID][GRID], direction[3] = {0};
		direction[axis] = sign;
		int bins[GRID*GRID], weights[GRID*GRID] = {0}, numBins = 0;
		for (int i = 0; i < GRID; ++i) for (int j = 0; j < GRID; ++j) {
			double start[3], hit[3], normal[3];
			start[axis] = sign > 0 ? bounds->hi[axis]+1 : bounds->lo[axis]-1;
			start[u] = bounds->lo[u]+du*i;
			start[v] = bounds->lo[v]+dv*j;
			depth[i][j] = HUGE_VAL;
			if (!mc_map_bake_probe(bake,start,direction,span+2,hit,normal,NULL) || normal[axis]*sign < .97)
				continue;
			depth[i][j] = hit[axis];
			int bin = (int)lround(hit[axis]/tolerance);
			int k = 0;
			while (k < numBins && bins[k] != bin)
				++k;
			if (k == numBins)
				bins[numBins++] = bin;
			++weights[k];
		}
		for (int trial = 0; trial < 4 && numBins; ++trial) {
			int top = 0;
			for (int k = 1; k < numBins; ++k)
				if (weights[k] > weights[top])
					top = k;
			if (weights[top] == 0)
				break;
			weights[top] = 0;
			unsigned char mask[GRID][GRID];
			for (int i = 0; i < GRID; ++i) for (int j = 0; j < GRID; ++j)
				mask[i][j] = fabs(depth[i][j]-bins[top]*tolerance) <= tolerance;
			rect_t r = largest_rectangle(mask);
			if (r.b-r.a < 3 || r.d-r.c < 3 || r.count < .73*component_area(mask,r))
				continue;
			double pos = 0;
			for (int i = r.a; i <= r.b; ++i) for (int j = r.c; j <= r.d; ++j)
				pos += depth[i][j]/r.count;
			region_t *p = &out[count++];
			p->axis = axis;
			p->sign = sign;
			p->plane = pos;
			p->box.lo[u] = bounds->lo[u]+du*(r.a+.5);
			p->box.hi[u] = bounds->lo[u]+du*(r.b-.5);
			p->box.lo[v] = bounds->lo[v]+dv*(r.c+.5);
			p->box.hi[v] = bounds->lo[v]+dv*(r.d-.5);
			p->box.lo[axis] = pos + (sign > 0 ? -.75 : -.09);
			p->box.hi[axis] = pos + (sign > 0 ? .09 : .75);
			p->area = (p->box.hi[u]-p->box.lo[u])*(p->box.hi[v]-p->box.lo[v]);
			p->cut = p->box;
			for (int k = 0; k < 3; ++k) {
				p->cut.lo[k] += .15;
				p->cut.hi[k] -= .15;
			}
			p->cut.lo[axis] = pos-tolerance;
			p->cut.hi[axis] = pos+tolerance;
			break;
		}
	}
	qsort(out, (size_t)count, sizeof(*out), largest_first);
	return count < 4 ? count : 4;
}

static double quadratic(double a, double b, double c, double t) {
	return (1-t)*(1-t)*a + 2*t*(1-t)*b + t*t*c;
}

static int fit_roundovers(const mc_map_bake *bake, const box_t *b, double tolerance, region_t *out) {
	const double width = b->hi[0]-b->lo[0], depth = b->hi[1]-b->lo[1];
	if (width < 1.8*depth || depth <= 0)
		return 0;
	int count = 0;
	const double y0 = b->lo[1]+.018*depth, y1 = b->lo[1]+.1*depth, up[3] = {0,0,1};
	for (int side = 0; side < 2; ++side) {
		double samples[23][9], x[23];
		int bestStart = 0, bestCount = 0, run = 0;
		for (int i = 0; i < 23; ++i) {
			x[i] = (side ? b->hi[0] : b->lo[0]) + (side ? -1 : 1)*width*(.02+.065*i/22);
			int ok = 1;
			for (int j = 0; j < 9; ++j) {
				double origin[3] = {x[i], y0+(y1-y0)*j/8, b->hi[2]+2}, hit[3], n[3];
				if (!mc_map_bake_probe(bake,origin,up,b->hi[2]-b->lo[2]+3,hit,n,NULL) ||
					n[2] < .4 || fabs(n[0]) > .45) {
					ok = 0;
					break;
				}
				samples[i][j] = hit[2];
			}
			if (ok) {
				double a = samples[i][0], c = samples[i][8], mid = 2*samples[i][4]-(a+c)*.5;
				ok = mid-c > -.4 && mid-(a+c)*.5 > .4 && c-a > 1.2;
				for (int j = 1; j < 8 && ok; ++j)
					ok = fabs(quadratic(a,mid,c,j/8.0)-samples[i][j]) <= tolerance*1.35;
			}
			run = ok ? run+1 : 0;
			if (run > bestCount) {
				bestStart = i-run+1;
				bestCount = run;
			}
		}
		if (bestCount < 4)
			continue;
		int first = bestStart, last = first+bestCount-1;
		if (side) {
			int swap = first;
			first = last;
			last = swap;
		}
		region_t *r = &out[count++];
		r->width = 3;
		r->height = 5;
		double middleX = (x[first]+x[last])*.5;
		/* Fit the midpoint between the two nearest sampled columns. */
		int m = bestStart+(bestCount-1)/2;
		double alpha = (middleX-x[m])/(x[m+1]-x[m]);
		for (int j = 0; j < 3; ++j) {
			double z[3], line[3][3];
			for (int k = 0; k < 3; ++k) {
				z[k] = k == 0 ? samples[first][j*4] : k == 2 ? samples[last][j*4] :
					samples[m][j*4] + alpha*(samples[m+1][j*4]-samples[m][j*4]);
				line[k][0] = k == 0 ? x[first] : k == 2 ? x[last] : middleX;
				line[k][1] = y0+(y1-y0)*j/2;
				line[k][2] = z[k]+.09;
				memcpy(r->control[k][2*j],line[k],sizeof(line[k]));
			}
			r->control[1][2*j][2] = 2*(z[1]+.09)-.5*(z[0]+z[2]+.18);
		}
		for (int i = 0; i < 3; ++i) for (int k = 0; k < 3; ++k) {
			double a = r->control[i][0][k], c = r->control[i][4][k];
			double m1 = 2*r->control[i][2][k]-(a+c)*.5;
			r->control[i][1][k] = (a+m1)*.5;
			r->control[i][3][k] = (m1+c)*.5;
		}
		double lo = HUGE_VAL, hi = -HUGE_VAL;
		for (int i = bestStart; i < bestStart+bestCount; ++i) for (int j = 0; j < 9; ++j) {
			lo = fmin(lo,samples[i][j]);
			hi = fmax(hi,samples[i][j]);
		}
		r->cut = (box_t){{x[first]+.09,y0+.09,lo-.25},{x[last]-.09,y1-.09,hi+.25}};
	}
	return count;
}

typedef struct {
	double p[3], n[3];
	int used;
} sample_t;

static double triangle_sample(const mc_surface_t *s, int i, double scale, sample_t *sample) {
	const int *f = s->indices+3*(size_t)i;
	const float *a = s->xyz+3*(size_t)f[0], *b = s->xyz+3*(size_t)f[1], *c = s->xyz+3*(size_t)f[2];
	double ab[3], ac[3];
	for (int k = 0; k < 3; ++k) {
		ab[k] = (b[k]-a[k])*scale;
		ac[k] = (c[k]-a[k])*scale;
		sample->p[k] = (a[k]+b[k]+c[k])*scale/3;
	}
	map_cross(ac,ab,sample->n);
	double area = length3(sample->n);
	if (area > 0)
		for (int k = 0; k < 3; ++k)
			sample->n[k] /= area;
	return area;
}

static int cylinder_match(const sample_t *s, const region_t *r, double tolerance, double *z, double *angle) {
	double x = map_dot(s->p,r->frame[0])-r->center[0], y = map_dot(s->p,r->frame[1])-r->center[1];
	double d2 = x*x+y*y, min = fmax(0,r->radius-tolerance), max = r->radius+tolerance;
	if (d2 < min*min || d2 > max*max)
		return 0;
	double a = x*map_dot(s->n,r->frame[0])+y*map_dot(s->n,r->frame[1]);
	if (a <= 0 || a*a < .80*d2)
		return 0;
	*z = map_dot(s->p,r->frame[2]);
	*angle = atan2(y,x);
	return 1;
}

static int cylinder_guess(const sample_t *a, const sample_t *b, double span, region_t *r) {
	double delta[3], dn[3];
	map_difference(a->p,b->p,delta);
	map_difference(a->n,b->n,dn);
	if (length3(delta) > .65*span)
		return 0;
	map_cross(a->n,b->n,r->frame[2]);
	double l = length3(r->frame[2]);
	if (l < .32)
		return 0;
	for (int k = 0; k < 3; ++k) {
		r->frame[2][k] /= l;
		r->frame[0][k] = a->n[k];
	}
	map_cross(r->frame[2],r->frame[0],r->frame[1]);
	r->radius = map_dot(delta,dn)/map_dot(dn,dn);
	if (r->radius <= .025*span || r->radius >= .55*span)
		return 0;
	for (int k = 0; k < 2; ++k)
		r->center[k] = .5*(map_dot(a->p,r->frame[k])+map_dot(b->p,r->frame[k]) -
							r->radius*(map_dot(a->n,r->frame[k])+map_dot(b->n,r->frame[k])));
	return 1;
}

static void cylinder_control(region_t *r) {
	int segments = (int)ceil(r->extent/(M_PI/4));
	r->width = 2*segments+1;
	r->height = 3;
	const double step = r->extent/segments;
	for (int i = 0; i < r->width; ++i) {
		double a = r->start+step*i/2;
		double rad = r->radius*(i%2 ? 2-cos(step/2) : 1);
		double x = r->center[0]+rad*cos(a), y = r->center[1]+rad*sin(a);
		for (int j = 0; j < 3; ++j) {
			double z = r->zmin+(r->zmax-r->zmin)*j/2;
			for (int k = 0; k < 3; ++k)
				r->control[i][j][k] = x*r->frame[0][k]+y*r->frame[1][k]+z*r->frame[2][k];
		}
	}
}

static int fit_cylinders(const mc_surface_t *s, const box_t *b, double scale, double tol, region_t *out) {
	/* Pick equal-area samples so densely tessellated trim cannot dominate the fit. */
	if (s->numTris < 128)
		return 0;
	const int capacity = s->numTris < 4096 ? s->numTris : 4096;
	sample_t *samples = mc_calloc((size_t)capacity,sizeof(*samples));
	sample_t sample = {0};
	double area = 0;
	for (int i = 0; i < s->numTris; ++i)
		area += triangle_sample(s,i,scale,&sample);
	int n = 0;
	double walked = 0, stride = area/capacity;
	for (int i = 0; area > 0 && i < s->numTris && n < capacity; ++i) {
		walked += triangle_sample(s,i,scale,&sample);
		while (n < capacity && walked > (n+.5)*stride)
			samples[n++] = sample;
	}

	double span = fmax(b->hi[0]-b->lo[0],fmax(b->hi[1]-b->lo[1],b->hi[2]-b->lo[2]));
	unsigned int rng = 42;
	int count = 0;
	for (; n > 0 && count < 4; ++count) {
		region_t best = {0};
		int strength = n/100 > 45 ? n/100 : 45;
		for (int trial = 0; trial < 1650; ++trial) {
			rng = rng*1664525u+1013904223u;
			int a = (int)((rng >> 8) % (unsigned)n);
			rng = rng*1664525u+1013904223u;
			int j = (int)((rng >> 8) % (unsigned)n);
			region_t r = {0};
			if (samples[a].used || samples[j].used || !cylinder_guess(&samples[a],&samples[j],span,&r))
				continue;
			int hits = 0;
			double zlo = HUGE_VAL, zhi = -HUGE_VAL, z, angle;
			for (int k = 0; k < n; ++k) {
				if (!samples[k].used && cylinder_match(&samples[k],&r,tol,&z,&angle)) {
					++hits;
					zlo = fmin(zlo,z);
					zhi = fmax(zhi,z);
				}
			}
			if (hits <= strength || zhi-zlo < .45*r.radius || zhi-zlo > 4*r.radius)
				continue;
			r.zmin = zlo+.055*(zhi-zlo);
			r.zmax = zhi-.055*(zhi-zlo);
			unsigned char occupied[24][6] = {{0}};
			unsigned char columns[24] = {0};
			int filled = 0;
			for (int k = 0; k < n; ++k) {
				if (samples[k].used || !cylinder_match(&samples[k],&r,tol,&z,&angle) || z < r.zmin || z >= r.zmax)
					continue;
				int x = (int)((angle+M_PI)*(24/(2*M_PI)))%24;
				int y = (int)(6*(z-r.zmin)/(r.zmax-r.zmin));
				if (y < 0 || y >= 6)
					continue;
				filled += !occupied[x][y];
				occupied[x][y] = 1;
				columns[x] = 1;
			}
			if (filled < 78)
				continue;
			int gap = 0, end = 0, run = 0;
			for (int k = 0; k < 48; ++k) {
				run = columns[k%24] ? 0 : run+1;
				if (run > gap) {
					gap = run;
					end = k;
				}
			}
			if (gap > 4)
				continue;
			r.start = gap ? ((end+1)%24 + .12)*(2*M_PI/24)-M_PI : 0;
			r.extent = gap ? (24-gap-.24)*(2*M_PI/24) : 2*M_PI;
			best = r;
			strength = hits;
		}
		if (best.radius == 0)
			break;
		out[count] = best;
		cylinder_control(&out[count]);
		for (int k = 0; k < n; ++k) {
			double z, angle;
			if (cylinder_match(&samples[k],&best,tol,&z,&angle))
				samples[k].used = 1;
		}
	}
	free(samples);
	return count;
}

static const double q3_matrix[2][3] = {{1.0/64,0,0},{0,1.0/64,0}};

static void write_scaled_face(FILE *f, const double a[3], const double b[3], const double c[3],
							  const double matrix[2][3], const char *shader, double scale) {
	const double points[3][3] = {
		{a[0]*scale,a[1]*scale,a[2]*scale}, {b[0]*scale,b[1]*scale,b[2]*scale}, {c[0]*scale,c[1]*scale,c[2]*scale}
	};
	double uv[2][3];
	for (int k = 0; k < 2; ++k) {
		uv[k][0] = matrix[k][0]/scale;
		uv[k][1] = matrix[k][1]/scale;
		uv[k][2] = matrix[k][2];
	}
	mc_map_write_face(f,points[0],points[1],points[2],uv,shader);
}

static void write_box(FILE *f, const box_t *b, int side, const double matrix[2][3],
					  const char *shader, const char *hidden, double scale) {
	double x=b->lo[0], y=b->lo[1], z=b->lo[2], X=b->hi[0], Y=b->hi[1], Z=b->hi[2];
	const double faces[6][3][3] = {
		{{x,y,z},{x,Y,z},{x,y,Z}}, {{X,y,z},{X,y,Z},{X,Y,z}},
		{{x,y,z},{x,y,Z},{X,y,z}}, {{x,Y,z},{X,Y,z},{x,Y,Z}},
		{{x,y,z},{X,y,z},{x,Y,z}}, {{x,y,Z},{x,Y,Z},{X,y,Z}},
	};
	fputs("{\nbrushDef\n{\n", f);
	for (int i = 0; i < 6; ++i)
		write_scaled_face(f,faces[i][0],faces[i][1],faces[i][2],i == side ? matrix : q3_matrix,
						  i == side ? shader : hidden,scale);
	fputs("}\n}\n", f);
}

static void write_patch(FILE *f, const region_t *r, const char *shader, double scale) {
	fprintf(f,"{\npatchDef2\n{\n%s\n( %d %d 0 0 0 )\n(\n",shader,r->width,r->height);
	for (int i = 0; i < r->width; ++i) {
		fputs("( ",f);
		for (int j = 0; j < r->height; ++j) {
			const double *p = r->control[i][j];
			fprintf(f,"( %.8g %.8g %.8g %.8g %.8g ) ",p[0]*scale,p[1]*scale,p[2]*scale,i/(r->width-1.0),j/(r->height-1.0));
		}
		fputs(")\n",f);
	}
	fputs(")\n}\n}\n",f);
}

static void patch_sample(const region_t *r, double u, double v, double p[3]) {
	int cols = (r->width-1)/2, rows = (r->height-1)/2;
	int i = (int)(u*cols), j = (int)(v*rows);
	i = i == cols ? cols-1 : i;
	j = j == rows ? rows-1 : j;
	double s = u*cols-i, t = v*rows-j;
	for (int k = 0; k < 3; ++k) {
		double line[3];
		for (int l = 0; l < 3; ++l) {
			const double (*row)[3] = &r->control[2*i+l][2*j];
			line[l] = quadratic(row[0][k],row[1][k],row[2][k],t);
		}
		p[k] = quadratic(line[0],line[1],line[2],s);
	}
}

static void fill_pixels(unsigned char *rgb, int width, int height, int *queue, int n, unsigned char *seen) {
	int pixels = width*height;
	for (int i = 0; i < n; ++i) {
		int p = queue[i], adj[4] = {p%width ? p-1 : -1, p%width < width-1 ? p+1 : -1,p-width,p+width};
		for (int k = 0; k < 4; ++k) {
			int q = adj[k];
			if (q >= 0 && q < pixels && !seen[q]) {
				seen[q] = 1;
				memcpy(rgb+3*q,rgb+3*p,3);
				queue[n++] = q;
			}
		}
	}
}

static int bake_region(const mc_map_bake *bake, const region_t *r, const char *path, double tolerance,
					   double matrix[2][3]) {
	double normal[3] = {0}, x[3] = {0}, y[3] = {0}, lo[2] = {0}, span[2] = {1,1};
	if (!r->width) {
		normal[r->axis] = r->sign;
		mc_map_texture_basis(normal,x,y);
		const double *axes[] = {x,y};
		for (int k = 0; k < 2; ++k) {
			double a = map_dot(r->box.lo,axes[k]), b = map_dot(r->box.hi,axes[k]);
			lo[k] = fmin(a,b);
			span[k] = fabs(a-b);
			matrix[k][k] = 1/span[k];
			matrix[k][2] = -lo[k]/span[k];
		}
	}
	const int width = !r->width || r->radius ? 256 : 96, height = !r->width ? 256 : 128;
	int n = 0, pixels = width*height;
	unsigned char *rgb = mc_malloc((size_t)pixels*3), *seen = mc_calloc((size_t)pixels,1);
	int *queue = mc_malloc((size_t)pixels*sizeof(*queue));
	for (int i = 0; i < height; ++i) for (int j = 0; j < width; ++j) {
		double u=(j+.5)/width, v=(i+.5)/height, p[3], hit[3], found[3];
		if (r->width) {
			patch_sample(r,u,v,p);
			double pu[3], pv[3], a[3], b[3];
			patch_sample(r,u+.0001,v,pu);
			patch_sample(r,u,v+.0001,pv);
			map_difference(pu,p,a);
			map_difference(pv,p,b);
			map_cross(a,b,normal);
			double l = length3(normal);
			if (l <= 0)
				continue;
			for (int k = 0; k < 3; ++k)
				normal[k] /= l;
		} else {
			for (int k = 0; k < 3; ++k)
				p[k] = (lo[0]+u*span[0])*x[k] + (lo[1]+v*span[1])*y[k];
			p[r->axis] = r->plane;
		}
		int index = i*width+j;
		if (mc_map_bake_probe(bake,p,normal,fmax(1.0,tolerance*2),hit,found,rgb+3*index)) {
			seen[index] = 1;
			queue[n++] = index;
		}
	}
	fill_pixels(rgb,width,height,queue,n,seen);
	int status = n ? mc_image_write_rgb(path,rgb,width,height) : 1;
	free(queue);
	free(seen);
	free(rgb);
	return status;
}

typedef struct {
	double p[3];
	float uv[2], normal[3];
	int source;
} vertex_t;

typedef struct {
	vertex_t *vertices;
	int *indices, *remap;
	int numVerts, numTris, vertCapacity, triCapacity;
	const region_t *regions;
	int numRegions;
	double tolerance, normal[3];
} detail_t;

#define CLIP_VERTICES (3+6*MAX_REGIONS)

static void emit_detail(detail_t *d, const vertex_t *poly, int n) {
	for (int i = 1; i+1 < n; ++i) {
		double a[3], b[3], normal[3];
		map_difference(poly[i].p,poly[0].p,a);
		map_difference(poly[i+1].p,poly[0].p,b);
		map_cross(a,b,normal);
		if (map_dot(normal,normal) < 1e-14)
			continue;
		if (d->numTris == d->triCapacity) {
			d->triCapacity = d->triCapacity ? 2*d->triCapacity : 128;
			d->indices = mc_realloc(d->indices,3*(size_t)d->triCapacity*sizeof(*d->indices));
		}
		const int corners[3] = {0,i,i+1};
		for (int k = 0; k < 3; ++k) {
			const vertex_t *v = &poly[corners[k]];
			int index = v->source < 0 ? -1 : d->remap[v->source];
			if (index < 0) {
				if (d->numVerts == d->vertCapacity) {
					d->vertCapacity = d->vertCapacity ? 2*d->vertCapacity : 128;
					d->vertices = mc_realloc(d->vertices,(size_t)d->vertCapacity*sizeof(*d->vertices));
				}
				index = d->numVerts++;
				d->vertices[index] = *v;
				if (v->source >= 0)
					d->remap[v->source] = index;
			}
			d->indices[3*(size_t)d->numTris+k] = index;
		}
		++d->numTris;
	}
}

static void split_polygon(const vertex_t *poly, int n, int axis, int sign, double bound,
						  vertex_t *inside, int *ni, vertex_t *outside, int *no) {
	*ni = *no = 0;
	for (int i = 0; i < n; ++i) {
		const vertex_t *a = &poly[i], *b = &poly[(i+1)%n];
		double da = sign*(a->p[axis]-bound), db = sign*(b->p[axis]-bound);
		if (da <= 0)
			inside[(*ni)++] = *a;
		if (da >= 0)
			outside[(*no)++] = *a;
		if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
			vertex_t cut = {.source = -1};
			double t = da/(da-db);
			for (int k = 0; k < 3; ++k) {
				cut.p[k] = a->p[k]+t*(b->p[k]-a->p[k]);
				cut.normal[k] = a->normal[k]+t*(b->normal[k]-a->normal[k]);
			}
			cut.p[axis] = bound;
			for (int k = 0; k < 2; ++k)
				cut.uv[k] = a->uv[k]+t*(b->uv[k]-a->uv[k]);
			inside[(*ni)++] = cut;
			outside[(*no)++] = cut;
		}
	}
}

static void clip_detail(detail_t *d, const vertex_t *poly, int n, int next) {
	for (; next < d->numRegions; ++next) {
		const region_t *r = &d->regions[next];
		if (r->radius) {
			int covered = 0;
			for (int i = 0; i < n; ++i) {
				sample_t sample = {0};
				memcpy(sample.p,poly[i].p,sizeof(sample.p));
				memcpy(sample.n,d->normal,sizeof(sample.n));
				double z, angle;
				if (!cylinder_match(&sample,r,d->tolerance,&z,&angle) || z < r->zmin || z > r->zmax)
					break;
				if (r->extent < 2*M_PI && fmod(angle-r->start+2*M_PI,2*M_PI) > r->extent)
					break;
				++covered;
			}
			if (covered == n)
				return;
			continue;
		}
		if ((!r->width && d->normal[r->axis]*r->sign < .94) || (r->width && d->normal[2] < .25))
			continue;
		int separated = 0;
		for (int k = 0; k < 3; ++k) {
			int below = 0, above = 0;
			for (int i = 0; i < n; ++i) {
				below += poly[i].p[k] <= r->cut.lo[k];
				above += poly[i].p[k] >= r->cut.hi[k];
			}
			separated |= below == n || above == n;
		}
		if (separated)
			continue;
		vertex_t a[CLIP_VERTICES], b[CLIP_VERTICES], outside[CLIP_VERTICES];
		memcpy(a,poly,(size_t)n*sizeof(*a));
		vertex_t *rest = a, *inside = b;
		for (int k = 0; k < 6 && n >= 3; ++k) {
			int ni, no, axis = k/2, sign = k%2 ? 1 : -1;
			split_polygon(rest,n,axis,sign,sign > 0 ? r->cut.hi[axis] : r->cut.lo[axis],inside,&ni,outside,&no);
			if (no >= 3)
				clip_detail(d,outside,no,next+1);
			vertex_t *temp = rest;
			rest = inside;
			inside = temp;
			n = ni;
		}
		return;
	}
	emit_detail(d,poly,n);
}

static void simplify_detail(mc_model_t *m, const mc_surface_t *s, double scale, float ratio) {
	mc_model_init(m);
	mc_model_add_frame(m);
	mc_surface_t *src = mc_model_add_surface(m);
	mc_surface_alloc(src,s->numVerts,s->numTris,1);
	for (size_t j = 0; j < (size_t)s->numVerts*3; ++j)
		src->xyz[j] = s->xyz[j]*scale;
	if (s->normal)
		memcpy(src->normal,s->normal,3*(size_t)s->numVerts*sizeof(float));
	if (s->st)
		memcpy(src->st,s->st,2*(size_t)s->numVerts*sizeof(float));
	memcpy(src->indices,s->indices,3*(size_t)s->numTris*sizeof(int));
	if (ratio < 1)
		mc_decimate_detail(m,ratio);
}

static double surface_coverage(const mc_surface_t *s, double scale, const mc_map_bake *target,
							   double tolerance) {
	sample_t sample;
	double area = 0, tested = 0;
	for (int i = 0; i < s->numTris; ++i)
		area += triangle_sample(s,i,scale,&sample);
	const int budget = s->numTris < 2048 ? s->numTris : 2048;
	int hits = 0, n = 0;
	double stride = budget ? area/budget : 0;
	for (int i = 0; stride > 0 && i < s->numTris && n < budget; ++i) {
		tested += triangle_sample(s,i,scale,&sample);
		if (tested <= (n+.5)*stride)
			continue;
		double hit[3], normal[3];
		int matched = mc_map_bake_probe(target,sample.p,sample.n,tolerance,hit,normal,NULL) &&
			map_dot(sample.n,normal) >= .5;
		while (n < budget && tested > (n+.5)*stride) {
			++n;
			hits += matched;
		}
	}
	return n ? (double)hits/n : 0;
}

static void copy_detail(mc_model_t *model, const mc_surface_t *s, const char *shader, double scale,
						float ratio, const region_t *regions, int n, double tolerance,
						const mc_map_bake *original, int automatic, double output_scale) {
	mc_model_t simplified;
	simplify_detail(&simplified,s,scale,ratio);
	if (automatic && ratio < 1.0f) {
		const mc_surface_t *reduced = &simplified.surfaces[0];
		double forward = 0, backward = 0;
		if (reduced->numTris) {
			mc_map_bake *candidate = mc_map_bake_create(reduced,1,NULL,"","textures/",0);
			forward = surface_coverage(s,scale,candidate,tolerance);
			backward = surface_coverage(reduced,1,original,tolerance);
			mc_map_bake_finish(candidate);
		}
		MC_LOG("map: detail coverage within %.2f units, source %.1f%%, reduced %.1f%%\n",
			   tolerance,forward*100,backward*100);
		if (forward < .95 || backward < .95) {
			mc_model_free(&simplified);
			simplify_detail(&simplified,s,scale,fminf(1,2*ratio));
		}
	}
	const mc_surface_t *src = &simplified.surfaces[0];
	detail_t d = {.regions = regions, .numRegions = n, .tolerance = tolerance};
	d.remap = mc_malloc((size_t)src->numVerts*sizeof(*d.remap));
	for (int i = 0; i < src->numVerts; ++i)
		d.remap[i] = -1;
	for (int i = 0; i < src->numTris; ++i) {
		vertex_t poly[3] = {0};
		sample_t face;
		if (triangle_sample(src,i,1,&face) < 1e-7)
			continue;
		memcpy(d.normal,face.n,sizeof(d.normal));
		for (int j = 0; j < 3; ++j) {
			int index = src->indices[3*(size_t)i+j];
			poly[j].source = index;
			for (int k = 0; k < 3; ++k)
				poly[j].p[k] = src->xyz[3*(size_t)index+k];
			memcpy(poly[j].normal,src->normal+3*(size_t)index,sizeof(poly[j].normal));
			memcpy(poly[j].uv,src->st+2*(size_t)index,sizeof(poly[j].uv));
		}
		clip_detail(&d,poly,3,0);
	}
	if (d.numTris) {
		/* PicoModel searches existing vertices linearly within each ASE object. */
		enum { ASE_BATCH_TRIS = 4096 };
		d.remap = mc_realloc(d.remap,(size_t)d.numVerts*sizeof(*d.remap));
		for (int i = 0; i < d.numVerts; ++i)
			d.remap[i] = -1;
		for (int first = 0; first < d.numTris;) {
			int nt = d.numTris-first < ASE_BATCH_TRIS ? d.numTris-first : ASE_BATCH_TRIS;
			const int *corners = d.indices+3*(size_t)first;
			int vertices[3*ASE_BATCH_TRIS], nv = 0;
			for (int i = 0; i < 3*nt; ++i) {
				int v = corners[i];
				if (d.remap[v] < 0) {
					d.remap[v] = nv;
					vertices[nv++] = v;
				}
			}
			mc_surface_t *out = mc_model_add_surface(model);
			mc_surface_alloc(out,nv,nt,1);
			snprintf(out->name,sizeof(out->name),"%.48s_%d",s->name,model->numSurfaces);
			mc_q_strncpy(out->shader,shader,sizeof(out->shader));
			for (int i = 0; i < 3*nt; ++i)
				out->indices[i] = d.remap[corners[i]];
			for (int i = 0; i < nv; ++i) {
				const vertex_t *v = &d.vertices[vertices[i]];
				for (int k = 0; k < 3; ++k)
					out->xyz[3*(size_t)i+k] = v->p[k]*output_scale;
				memcpy(out->normal+3*(size_t)i,v->normal,sizeof(v->normal));
				memcpy(out->st+2*(size_t)i,v->uv,sizeof(v->uv));
				d.remap[vertices[i]] = -1;
			}
			first += nt;
		}
	}
	free(d.remap);
	free(d.indices);
	free(d.vertices);
	mc_model_free(&simplified);
}

typedef struct {
	int lo[3], hi[3], filled;
} clip_region_t;

typedef struct {
	size_t stride[3];
	int *sum;
} clip_grid_t;

static int clip_count(const clip_grid_t *grid, const clip_region_t *r) {
	int count = 0;
	for (int mask = 0; mask < 8; ++mask) {
		size_t index = 0;
		int sign = 1;
		for (int k = 0; k < 3; ++k) {
			int high = mask & (1<<k);
			index += (high ? r->hi[k] : r->lo[k])*grid->stride[k];
			sign *= high ? 1 : -1;
		}
		count += sign*grid->sum[index];
	}
	return count;
}

static int clip_volume(const clip_region_t *r) {
	return (r->hi[0]-r->lo[0])*(r->hi[1]-r->lo[1])*(r->hi[2]-r->lo[2]);
}

static void trim_clip(const clip_grid_t *grid, clip_region_t *r) {
	r->filled = clip_count(grid,r);
	if (!r->filled)
		return;
	for (int k = 0; k < 3; ++k) {
		clip_region_t slice = *r;
		slice.hi[k] = slice.lo[k]+1;
		while (!clip_count(grid,&slice)) {
			++r->lo[k];
			++slice.lo[k];
			++slice.hi[k];
		}
		slice = *r;
		slice.lo[k] = slice.hi[k]-1;
		while (!clip_count(grid,&slice)) {
			--r->hi[k];
			--slice.lo[k];
			--slice.hi[k];
		}
	}
}

static void split_clip(const clip_grid_t *grid, const clip_region_t *r, clip_region_t pair[2]) {
	int best_cost = INT_MAX, best_balance = INT_MAX;
	for (int k = 0; k < 3; ++k) {
		for (int plane = r->lo[k]+1; plane < r->hi[k]; ++plane) {
			clip_region_t a = *r, b = *r;
			a.hi[k] = b.lo[k] = plane;
			trim_clip(grid,&a);
			trim_clip(grid,&b);
			int cost = clip_volume(&a)+clip_volume(&b);
			int balance = abs(clip_volume(&a)-clip_volume(&b));
			if (cost < best_cost || (cost == best_cost && balance < best_balance)) {
				pair[0] = a;
				pair[1] = b;
				best_cost = cost;
				best_balance = balance;
			}
		}
	}
}

typedef struct {
	double p[3], slope[2];
	unsigned char state;
	int unsupported;
} support_sample_t;

enum { MIN_SHEET_SAMPLES = 24 };

static int clip_has_support(const clip_region_t *regions, int count, const double origin[3],
							double step, const double hit[3], int axis) {
	double cell[3];
	for (int k = 0; k < 3; ++k)
		cell[k] = (hit[k]-origin[k])/step;
	for (int i = 0; i < count; ++i) {
		const clip_region_t *r = &regions[i];
		int contains = 2*r->filled >= clip_volume(r);
		for (int k = 0; k < 3; ++k)
			contains = contains && cell[k] >= r->lo[k]-(k == axis ? .1 : 0) &&
					   cell[k] < r->hi[k]+(k == axis ? .35 : 0);
		if (contains)
			return 1;
	}
	return 0;
}

static int write_support(FILE *f, const support_sample_t *sample, const int *group, int total,
						 double step, int axis, const char *shader, double scale) {
	enum { SIDES = 12 };
	double center[3] = {0};
	for (int i = 0; i < total; ++i)
		for (int k = 0; k < 3; ++k)
			center[k] += sample[group[i]].p[k]/total;
	double xx = 0, yy = 0, xy = 0, xz = 0, yz = 0;
	double limit[SIDES], normal[SIDES][2];
	double radius = 0;
	for (int i = 0; i < SIDES; ++i) {
		double a = i*(2*M_PI/SIDES);
		normal[i][0] = cos(a);
		normal[i][1] = sin(a);
		limit[i] = -HUGE_VAL;
	}
	for (int i = 0; i < total; ++i) {
		double p[3];
		map_difference(sample[group[i]].p,center,p);
		xx += p[0]*p[0]; yy += p[1]*p[1]; xy += p[0]*p[1]; xz += p[0]*p[2]; yz += p[1]*p[2];
		radius = fmax(radius,fmax(fabs(p[0]),fabs(p[1])));
		for (int j = 0; j < SIDES; ++j)
			limit[j] = fmax(limit[j],normal[j][0]*p[0]+normal[j][1]*p[1]);
	}
	double det = xx*yy-xy*xy;
	if (det <= 1e-10)
		return 0;
	double sx = (xz*yy-yz*xy)/det, sy = (yz*xx-xz*xy)/det;
	if (sx*sx+sy*sy > (axis == 2 ? .95 : 2.0))
		return 0;
	int flat = 0;
	for (int i = 0; i < total; ++i) {
		double p[3];
		map_difference(sample[group[i]].p,center,p);
		flat += fabs(p[2]-sx*p[0]-sy*p[1]) <= step;
	}
	if (flat < .9*total)
		return 0;

	radius += step;
	double ring[SIDES+4][2] = {{-radius,-radius},{radius,-radius},{radius,radius},{-radius,radius}};
	int n = 4;
	for (int i = 0; i < SIDES; ++i) {
		double next[SIDES+4][2];
		int vertices = 0;
		double boundary = limit[i]+step*(axis == 2 ? .25 : .55);
		for (int j = 0; j < n; ++j) {
			const double *a = ring[j], *b = ring[(j+1)%n];
			double da = a[0]*normal[i][0]+a[1]*normal[i][1]-boundary;
			double db = b[0]*normal[i][0]+b[1]*normal[i][1]-boundary;
			if (da <= 0) {
				memcpy(next[vertices++],a,2*sizeof(double));
			}
			if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
				double t = da/(da-db);
				for (int k = 0; k < 2; ++k)
					next[vertices][k] = a[k]+t*(b[k]-a[k]);
				++vertices;
			}
		}
		n = vertices;
		memcpy(ring,next,(size_t)n*sizeof(*ring));
	}
	if (n < 3)
		return 0;
	double area = 0;
	for (int i = 0; i < n; ++i) {
		const double *a = ring[i], *b = ring[(i+1)%n];
		area += a[0]*b[1]-a[1]*b[0];
	}
	/* A compact footprint avoids putting solid material over a concave opening. */
	if (total*step*step < .38*area)
		return 0;
	double bottom[SIDES+4][3], top[SIDES+4][3];
	int u = (axis+1)%3, v = (axis+2)%3;
	for (int i = 0; i < n; ++i) {
		top[i][u] = bottom[i][u] = center[0]+ring[i][0];
		top[i][v] = bottom[i][v] = center[1]+ring[i][1];
		double z = center[2]+sx*ring[i][0]+sy*ring[i][1];
		top[i][axis] = z+(axis == 2 ? -.12 : .55)*step;
		bottom[i][axis] = axis == 2 ? top[i][axis]-fmax(.4*step,1/scale) : z-fmax(.55*step,1/scale);
	}
	int far = 1, wide = 2;
	for (int i = 2; i < n; ++i)
		if (hypot(ring[i][0]-ring[0][0],ring[i][1]-ring[0][1]) >
			hypot(ring[far][0]-ring[0][0],ring[far][1]-ring[0][1]))
			far = i;
	double separation = 0;
	for (int i = 1; i < n; ++i) {
		double cross = (ring[far][0]-ring[0][0])*(ring[i][1]-ring[0][1])-
			(ring[far][1]-ring[0][1])*(ring[i][0]-ring[0][0]);
		if (fabs(cross) > fabs(separation)) {
			wide = i;
			separation = cross;
		}
	}
	if (fabs(separation) < step*step)
		return 0;
	if (separation < 0) {
		int swap = far;
		far = wide;
		wide = swap;
	}
	fputs("{\nbrushDef\n{\n",f);
	write_scaled_face(f,bottom[0],bottom[far],bottom[wide],q3_matrix,shader,scale);
	write_scaled_face(f,top[0],top[wide],top[far],q3_matrix,shader,scale);
	for (int i = 0; i < n; ++i)
		write_scaled_face(f,bottom[i],top[i],bottom[(i+1)%n],q3_matrix,shader,scale);
	fputs("}\n}\n",f);
	return 1;
}

static int write_wall_section(FILE *f, const support_sample_t *sample, int *group, int total,
							  double step, int axis, const char *shader, double scale, int budget) {
	if (!budget || total < MIN_SHEET_SAMPLES)
		return 0;
	int unsupported = 0;
	for (int i = 0; i < total; ++i)
		unsupported += sample[group[i]].unsupported;
	if (unsupported < 8 || 4*unsupported < total)
		return 0;
	if (write_support(f,sample,group,total,step,axis,shader,scale))
		return 1;
	if (total < 2*MIN_SHEET_SAMPLES)
		return 0;

	/* A folded or concave sheet can need multiple prisms to follow its surface. */
	double lo[2] = {HUGE_VAL,HUGE_VAL}, hi[2] = {-HUGE_VAL,-HUGE_VAL};
	for (int i = 0; i < total; ++i) {
		for (int k = 0; k < 2; ++k) {
			lo[k] = fmin(lo[k],sample[group[i]].p[k]);
			hi[k] = fmax(hi[k],sample[group[i]].p[k]);
		}
	}
	int along = hi[1]-lo[1] > hi[0]-lo[0];
	double mid = (lo[along]+hi[along])*.5;
	int split = 0;
	for (int i = 0; i < total; ++i) {
		if (sample[group[i]].p[along] < mid) {
			int index = group[split];
			group[split++] = group[i];
			group[i] = index;
		}
	}
	if (!split || split == total)
		return 0;
	int written = write_wall_section(f,sample,group,split,step,axis,shader,scale,budget);
	return written+write_wall_section(f,sample,group+split,total-split,step,axis,shader,scale,budget-written);
}

typedef struct {
	int offset, count;
} sheet_t;

static int largest_sheet_first(const void *a, const void *b) {
	const sheet_t *left = a, *right = b;
	int diff = right->count-left->count;
	return diff ? diff : left->offset-right->offset;
}

static int write_thin_supports(FILE *f, const mc_map_bake *bake, const clip_region_t *regions, int count,
							   const double origin[3], double step, const int n[3], int axis, int sign,
							   const char *shader, double scale) {
	int u = (axis+1)%3, v = (axis+2)%3;
	int width = n[u], height = n[v], samples = width*height;
	int limit = axis == 2 ? 8 : 6;
	support_sample_t *sample = mc_calloc((size_t)samples,sizeof(*sample));
	int *groups = mc_malloc((size_t)samples*sizeof(*groups));
	sheet_t *sheets = axis == 2 ? NULL : mc_malloc((size_t)(samples/MIN_SHEET_SAMPLES)*sizeof(*sheets));
	double direction[3] = {0};
	direction[axis] = sign;
	double depth = n[axis]*step;
	/* shortcut: use the first exposed sheet per column, sample multiple hits for nested sheets. */
	for (int y = 0; y < height; ++y) for (int x = 0; x < width; ++x) {
		support_sample_t *p = &sample[y*width+x];
		double start[3], hit[3], normal[3];
		start[u] = origin[u]+(x+.5)*step;
		start[v] = origin[v]+(y+.5)*step;
		start[axis] = origin[axis]+(sign > 0 ? depth : 0);
		if (mc_map_bake_probe(bake,start,direction,depth,hit,normal,NULL) &&
			normal[axis]*sign >= (axis == 2 ? .7 : .57)) {
			p->state = 1;
			p->unsupported = !clip_has_support(regions,count,origin,step,hit,axis);
			p->p[0] = hit[u];
			p->p[1] = hit[v];
			p->p[2] = hit[axis];
			p->slope[0] = -normal[u]/normal[axis];
			p->slope[1] = -normal[v]/normal[axis];
		}
	}

	int written = 0, offset = 0, sheet_count = 0;
	for (int i = 0; i < samples && written < limit; ++i) {
		if (sample[i].state != 1)
			continue;
		int total = 1, unsupported = 0;
		int *group = groups+offset;
		group[0] = i;
		sample[i].state = 2;
		for (int j = 0; j < total; ++j) {
			int p = group[j], x = p%width, y = p/width;
			unsupported += sample[p].unsupported;
			int neighbors[] = {x ? p-1 : -1,x+1<width ? p+1 : -1,y ? p-width : -1,y+1<height ? p+width : -1};
			for (int k = 0; k < 4; ++k) {
				int q = neighbors[k];
				if (q < 0 || sample[q].state != 1)
					continue;
				double dz = sample[q].p[2]-sample[p].p[2];
				if (axis != 2) {
					int along = k/2;
					double prediction = .5*(sample[p].slope[along]+sample[q].slope[along]);
					dz -= (k%2 ? step : -step)*prediction;
				}
				if (fabs(dz) <= .9*step) {
					group[total++] = q;
					sample[q].state = 2;
				}
			}
		}
		if (total < MIN_SHEET_SAMPLES || unsupported < 8 || 4*unsupported < total)
			continue;
		if (axis == 2) {
			written += write_support(f,sample,group,total,step,axis,shader,scale);
		} else {
			sheets[sheet_count++] = (sheet_t){offset,total};
			offset += total;
		}
	}
	if (sheets) {
		qsort(sheets,(size_t)sheet_count,sizeof(*sheets),largest_sheet_first);
		for (int i = 0; i < sheet_count && written < limit; ++i)
			written += write_wall_section(f,sample,groups+sheets[i].offset,sheets[i].count,
										  step,axis,shader,scale,limit-written);
	}
	free(sheets);
	free(groups);
	free(sample);
	return written;
}

static int write_collision(FILE *f, const mc_model_t *m, double fit_scale, const char *shader, double scale) {
	enum { MAX_GRID = 96, MAX_BRUSHES = 128 };
	size_t nv = 0, nt = 0;
	const mc_surface_t *source = NULL;
	for (int i = 0; i < m->numSurfaces; ++i) {
		const mc_surface_t *s = &m->surfaces[i];
		if (!s->lod && s->numTris) {
			source = s;
			nv += s->numVerts;
			nt += s->numTris;
		}
	}
	if (!source || nv > INT_MAX || nt > INT_MAX)
		return -1;
	mc_surface_t combined = {0};
	if (nt != (size_t)source->numTris) {
		combined.numVerts = (int)nv;
		combined.numTris = (int)nt;
		combined.xyz = mc_malloc(3*nv*sizeof(*combined.xyz));
		combined.indices = mc_malloc(3*nt*sizeof(*combined.indices));
		size_t v = 0, t = 0;
		for (int i = 0; i < m->numSurfaces; ++i) {
			const mc_surface_t *s = &m->surfaces[i];
			if (s->lod || !s->numTris)
				continue;
			memcpy(combined.xyz+3*v,s->xyz,3*(size_t)s->numVerts*sizeof(float));
			for (size_t j = 0; j < 3*(size_t)s->numTris; ++j)
				combined.indices[t++] = (int)v+s->indices[j];
			v += s->numVerts;
		}
		source = &combined;
	}
	box_t bounds = surface_bounds(source,fit_scale);
	double span = 0;
	for (int k = 0; k < 3; ++k)
		span = fmax(span,bounds.hi[k]-bounds.lo[k]);
	if (!(span > 0)) {
		free(combined.xyz);
		free(combined.indices);
		return 0;
	}
	double step = fmax(span/(MAX_GRID-2),.25);
	clip_grid_t grid;
	clip_region_t regions[MAX_BRUSHES] = {0};
	int n[3];
	size_t dense = 1, summed = 1;
	for (int k = 0; k < 3; ++k) {
		bounds.lo[k] -= step;
		regions[0].hi[k] = n[k] = (int)ceil((bounds.hi[k]-bounds.lo[k])/step)+1;
		grid.stride[k] = summed;
		dense *= n[k];
		summed *= n[k]+1;
	}
	unsigned char *cells = mc_calloc(dense,1);
	grid.sum = mc_calloc(summed,sizeof(*grid.sum));
	mc_map_bake *bake = mc_map_bake_create(source,fit_scale,NULL,"","textures/",0);
	mc_map_bake_voxels(bake,bounds.lo,step,n,cells);
	for (int z = 1; z <= n[2]; ++z) for (int y = 1; y <= n[1]; ++y) for (int x = 1; x <= n[0]; ++x) {
		unsigned char flags = cells[(x-1)+(size_t)n[0]*((y-1)+(size_t)n[1]*(z-1))];
		int inside = flags & 7;
		int filled = (flags & 8) || (inside & (inside-1));
		size_t sx = grid.stride[0], sy = grid.stride[1], sz = grid.stride[2];
		size_t i = x*sx+y*sy+z*sz;
		grid.sum[i] = filled+grid.sum[i-sx]+grid.sum[i-sy]+grid.sum[i-sz]-
			grid.sum[i-sx-sy]-grid.sum[i-sx-sz]-grid.sum[i-sy-sz]+grid.sum[i-sx-sy-sz];
	}
	free(cells);

	trim_clip(&grid,&regions[0]);
	int filled = regions[0].filled, count = filled ? 1 : 0;
	while (count && count < MAX_BRUSHES) {
		int split = -1, excess = 0;
		for (int i = 0; i < count; ++i) {
			int volume = clip_volume(&regions[i]), empty = volume-regions[i].filled;
			if (empty > excess && 10*empty > volume) {
				excess = empty;
				split = i;
			}
		}
		if (split < 0)
			break;
		clip_region_t pair[2];
		split_clip(&grid,&regions[split],pair);
		regions[split] = pair[0];
		regions[count++] = pair[1];
	}
	int written = 0, covered = 0, box_cells = 0;
	for (int i = 0; i < count; ++i) {
		const clip_region_t *r = &regions[i];
		/* Do not turn a sparse cluster into a large invisible wall at the brush limit. */
		if (2*r->filled < clip_volume(r))
			continue;
		box_t box;
		for (int k = 0; k < 3; ++k) {
			box.lo[k] = bounds.lo[k]+step*r->lo[k];
			box.hi[k] = bounds.lo[k]+step*r->hi[k];
		}
		write_box(f,&box,-1,q3_matrix,shader,shader,scale);
		covered += r->filled;
		box_cells += clip_volume(r);
		++written;
	}
	int supports = write_thin_supports(f,bake,regions,count,bounds.lo,step,n,2,1,shader,scale);
	int walls = 0;
	for (int axis = 0; axis < 2; ++axis)
		for (int sign = -1; sign <= 1; sign += 2)
			walls += write_thin_supports(f,bake,regions,count,bounds.lo,step,n,axis,sign,shader,scale);
	mc_map_bake_finish(bake);
	free(combined.xyz);
	free(combined.indices);
	free(grid.sum);
	if (supports)
		MC_LOG("map: added %d thin walkable supports\n",supports);
	if (walls)
		MC_LOG("map: added %d thin wall clips\n",walls);
	if (filled)
		MC_LOG("map: collision covers %.1f%% of occupied cells with %d brushes (%.3g unit cells, %.1f%% empty brush volume)\n",
			   covered*100.0/filled,written,step*scale,box_cells ? (box_cells-covered)*100.0/box_cells : 0);
	return written+supports+walls;
}

static int register_shader(const char *dir, const char *name) {
	char list[MC_MAX_PATH], line[1024];
	mc_join_path(list,sizeof(list),dir,"shaderlist.txt");
	FILE *f = fopen(list,"a+");
	if (!f)
		return -1;
	rewind(f);
	int found = 0;
	while (fgets(line,sizeof(line),f)) {
		line[strcspn(line,"\r\n")] = '\0';
		if (!strcmp(line,name))
			found = 1;
	}
	int rc = ferror(f) || (!found && fprintf(f,"\n%s\n",name) < 0);
	return fclose(f) || rc ? -1 : 0;
}

static void write_vertex_shader(FILE *out, const char *name, const char *image) {
	fprintf(out,"%s\n{\n qer_editorimage %s\n surfaceparm nonsolid\n surfaceparm nomarks\n"
			" surfaceparm nolightmap\n {\n map %s\n rgbGen vertex\n }\n}\n",name,image,image);
}

int mc_save_hybrid_map(const char *path, const mc_model_t *m, double scale, double fit_scale, float ratio,
					   const char *const *asset_roots) {
	size_t triangles;
	if (!(fit_scale > 0) || !isfinite(fit_scale) || mc_map_check_geometry(m,scale,&triangles))
		return -1;
	/* Keep fitting and texture sampling stable as the prop is enlarged for a map. */
	fit_scale = fmin(scale,fit_scale);
	const double output_scale = scale/fit_scale;
	int automatic = ratio < 0;
	if (automatic)
		ratio = (float)fmin(1.0,16000.0/triangles);

	char dir[MC_MAX_PATH], parent[MC_MAX_PATH], root[MC_MAX_PATH], prefix[MC_MAX_QPATH];
	mc_dirname(path,parent,sizeof(parent));
	mc_ensure_directory(parent);
	if (mc_map_texture_directory(path,dir,prefix))
		return -1;
	mc_dirname(dir,parent,sizeof(parent));
	mc_dirname(parent,root,sizeof(root));
	if (!root[0])
		mc_q_strncpy(root,"/",sizeof(root));

	FILE *map = tmpfile(), *shaders = tmpfile();
	if (!map || !shaders) {
		if (map) fclose(map);
		if (shaders) fclose(shaders);
		return -1;
	}
	mc_model_t detail;
	mc_model_init(&detail);
	mc_model_add_frame(&detail);
	fputs("{\n\"classname\" \"worldspawn\"\n",map);
	int brushes = 0, patches = 0, collision = 0, use_shaders = 0, rc = 0;
	char hidden[MC_MAX_QPATH];
	mc_join_path(hidden,sizeof(hidden),prefix,"collision");
	const double tolerance = .4;
	for (int i = 0; i < m->numSurfaces && !rc; ++i) {
		const mc_surface_t *s = &m->surfaces[i];
		if (s->lod || !s->numTris)
			continue;
		char fallback[MC_MAX_QPATH], image[MC_MAX_PATH] = "";
		mc_map_shader(s,fallback);
		size_t len = strlen(prefix);
		if (!strncmp(s->texture,prefix,len) && s->texture[len] == '/')
			mc_join_path(image,sizeof(image),dir,mc_basename(s->texture));
		else if (s->texture[0])
			mc_find_texture_file(s->texture,asset_roots,image,sizeof(image));
		mc_map_bake *bake = mc_map_bake_create(s,fit_scale,image[0] ? image : NULL,dir,prefix,i);
		if (!bake && image[0]) {
			image[0] = 0;
			bake = mc_map_bake_create(s,fit_scale,NULL,dir,prefix,i);
		}
		if (!bake) {
			rc = -1;
			break;
		}
		box_t bounds = surface_bounds(s,fit_scale);
		region_t regions[MAX_REGIONS] = {0};
		int n = fit_planes(bake,&bounds,tolerance,regions);
		memset(regions+n,0,(MAX_REGIONS-n)*sizeof(*regions));
		n += fit_roundovers(bake,&bounds,tolerance,regions+n);
		n += fit_cylinders(s,&bounds,fit_scale,tolerance,regions+n);
		int accepted = 0;
		for (int j = 0; j < n; ++j) {
			const region_t *r = &regions[j];
			char name[32], shader[MC_MAX_QPATH], texture[MC_MAX_PATH];
			snprintf(name,sizeof(name),"fit_%d_%d",i,j);
			mc_join_path(shader,sizeof(shader),prefix,name);
			double matrix[2][3] = {{0}};
			if (image[0]) {
				snprintf(name,sizeof(name),"fit_%d_%d.png",i,j);
				mc_join_path(texture,sizeof(texture),dir,name);
				int result = bake_region(bake,r,texture,tolerance,matrix);
				if (result > 0)
					continue;
				if (result < 0) {
					rc = -1;
					break;
				}
			} else {
				memcpy(matrix,q3_matrix,sizeof(matrix));
			}
			if (r->width) {
				if (image[0])
					mc_join_path(texture,sizeof(texture),prefix,name);
				else
					mc_join_path(texture,sizeof(texture),"textures",fallback);
				write_vertex_shader(shaders,shader,texture);
				use_shaders = 1;
				write_patch(map,r,shader+9,output_scale);
				++patches;
			} else {
				write_box(map,&r->box,2*r->axis+(r->sign > 0),matrix,image[0] ? shader+9 : fallback,hidden+9,output_scale);
				++brushes;
			}
			regions[accepted++] = *r;
		}
		if (!rc) {
			char material[MC_MAX_QPATH];
			int local_image = image[0] && !strncmp(s->texture,prefix,len) && s->texture[len] == '/';
			if (local_image) {
				mc_q_strncpy(material,s->texture,sizeof(material));
				mc_strip_extension(material);
			} else if (!strncmp(s->shader,"models/",7) && !strcmp(s->shader,fallback)) {
				mc_q_strncpy(material,fallback,sizeof(material));
			} else {
				mc_join_path(material,sizeof(material),"textures",fallback);
			}
			int before = detail.numSurfaces;
			copy_detail(&detail,s,material,fit_scale,ratio,regions,accepted,tolerance,bake,automatic,output_scale);
			for (int j = 0; j < before && local_image; ++j)
				local_image = strcmp(detail.surfaces[j].shader,material) != 0;
			if (detail.numSurfaces > before && local_image) {
				write_vertex_shader(shaders,material,s->texture);
				use_shaders = 1;
			}
		}
		mc_map_bake_finish(bake);
	}
	if (!rc) {
		collision = write_collision(map,m,fit_scale,hidden+9,output_scale);
		if (collision < 0)
			rc = -1;
	}
	fputs("}\n",map);
	if (brushes || collision) {
		fprintf(shaders,"%s\n{\n surfaceparm nodraw\n surfaceparm nolightmap\n}\n",hidden);
		use_shaders = 1;
	}
	if (!rc && detail.numSurfaces) {
		char models[MC_MAX_PATH], subdir[MC_MAX_PATH], file[MC_MAX_PATH], relative[MC_MAX_QPATH];
		mc_join_path(models,sizeof(models),root,"models");
		mc_join_path(subdir,sizeof(subdir),models,mc_basename(prefix));
		mc_ensure_directory(models);
		mc_ensure_directory(subdir);
		mc_join_path(file,sizeof(file),subdir,"detail.ase");
		snprintf(relative,sizeof(relative),"models/%s/detail.ase",mc_basename(prefix));
		mc_mesh_stats_t before, after;
		rc = mc_mesh_topology(&detail,output_scale*1e-4,1,&before);
		if (!rc && mc_verbose > 0) {
			rc = mc_mesh_topology(&detail,output_scale*1e-4,0,&after);
			if (!rc)
				MC_LOG("map: ASE topology: %zu T-junction edges stitched, %zu boundary edges remain\n",
					   before.junctions,after.boundary);
		}
		if (!rc)
			rc = mc_save_ase(file,&detail);
		fprintf(map,"{\n\"classname\" \"misc_model\"\n\"model\" \"%s\"\n"
				"\"origin\" \"0 0 0\"\n\"spawnflags\" \"64\"\n}\n",relative);
	}
	mc_model_free(&detail);
	for (int pass = 0; pass < 2 && !rc; ++pass) {
		FILE *from = pass ? map : shaders;
		if (ferror(from)) {
			rc = -1;
			break;
		}
		if (!pass && !use_shaders)
			continue;
		char target[MC_MAX_PATH], scripts[MC_MAX_PATH], name[MC_MAX_QPATH];
		if (pass) {
			mc_q_strncpy(target,path,sizeof(target));
		} else {
			mc_join_path(scripts,sizeof(scripts),root,"scripts");
			mc_ensure_directory(scripts);
			snprintf(name,sizeof(name),"%s.shader",mc_basename(prefix));
			mc_join_path(target,sizeof(target),scripts,name);
		}
		FILE *out = fopen(target,"wb");
		if (!out) {
			rc = -1;
			break;
		}
		rewind(from);
		char buffer[4096];
		size_t read;
		while ((read = fread(buffer,1,sizeof(buffer),from)) && fwrite(buffer,1,read,out) == read)
			;
		rc = ferror(from) || ferror(out);
		rc |= fclose(out) != 0;
		if (!pass && !rc)
			rc = register_shader(scripts,mc_basename(prefix));
	}
	fclose(map);
	fclose(shaders);
	if (!rc && mc_verbose >= 0)
		printf("wrote %s (%d fitted brushes, %d patches, %d collision brushes)\n",
			   path,brushes,patches,collision);
	return rc ? -1 : 0;
}
