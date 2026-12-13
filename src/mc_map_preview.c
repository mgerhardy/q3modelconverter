/* Compile Quake 3 source geometry and ask NetRadiant q3map2 for a glTF preview. */
#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif

#include "mc_common.h"
#include "cgltf.h"
#include "cgltf_write.h"

#include <errno.h>
#ifdef _WIN32
#include <direct.h>
#include <process.h>
#include <windows.h>
#else
#include <strings.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

static int run_q3map2(const char *const *args) {
#ifdef _WIN32
	const char *quoted[96];
	size_t count = 0;
	for (; args[count]; ++count) {
		const char *s = args[count];
		char *value = mc_malloc(2 * strlen(s) + 3);
		char *out = value;
		*out++ = '"';
		while (*s) {
			size_t slashes = 0;
			while (*s == '\\') {
				++slashes;
				++s;
			}
			if (*s == '"' || !*s)
				slashes *= 2;
			while (slashes--)
				*out++ = '\\';
			if (*s == '"')
				*out++ = '\\';
			if (*s)
				*out++ = *s++;
		}
		*out++ = '"';
		*out = 0;
		quoted[count] = value;
	}
	quoted[count] = NULL;
	int status = (int)_spawnvp(_P_WAIT, args[0], quoted);
	for (size_t i = 0; i < count; ++i)
		free((void *)quoted[i]);
	return status;
#else
	pid_t child = fork();
	if (child < 0)
		return -1;
	if (child == 0) {
		execvp(args[0], (char *const *)args);
		perror(args[0]);
		_exit(127);
	}
	int status;
	pid_t ret;
	do {
		ret = waitpid(child, &status, 0);
	} while (ret < 0 && errno == EINTR);
	return ret >= 0 && WIFEXITED(status) ? WEXITSTATUS(status) : -1;
#endif
}

static int preview_dir(char dir[MC_MAX_PATH], const char *output) {
	char parent[MC_MAX_PATH];
	mc_dirname(output, parent, sizeof(parent));
	if (!parent[0])
		mc_q_strncpy(parent, "/", sizeof(parent));
#ifdef _WIN32
	if (strlen(parent) + 32 >= MAX_PATH || !GetTempFileNameA(parent, "mcp", 0, dir))
		return -1;
	if (remove(dir) != 0 || _mkdir(dir) != 0)
		return -1;
#else
	if (strlen(parent) + 48 >= MC_MAX_PATH)
		return -1;
	mc_join_path(dir, MC_MAX_PATH, parent, ".mc-preview-XXXXXX");
	if (!mkdtemp(dir))
		return -1;
#endif
	return 0;
}

static void clear_preview_dir(const char *dir) {
	const char *files[] = {"scene.map", "scene.bsp", "scene.glb", "scene.gltf", "scene.srf",
						   "scene.prt", "scene.lin", "scene.por", "scripts/shaderlist.txt", "scripts/mc_preview.shader"};
	char path[MC_MAX_PATH];
	for (size_t i = 0; i < sizeof(files)/sizeof(files[0]); ++i) {
		mc_join_path(path, sizeof(path), dir, files[i]);
		remove(path);
	}
	mc_join_path(path, sizeof(path), dir, "scripts");
#ifdef _WIN32
	_rmdir(path);
	_rmdir(dir);
#else
	rmdir(path);
	rmdir(dir);
#endif
}

/* The first entity is worldspawn. Ignore braces in quoted keys and comments. */
static const char *world_end(const char *p) {
	int depth = 0;
	for (; *p; ++p) {
		if (*p == '"') {
			for (++p; *p && *p != '"'; ++p)
				if (*p == '\\' && p[1])
					++p;
			if (!*p)
				return NULL;
		} else if (p[0] == '/' && p[1] == '/') {
			while (p[1] && p[1] != '\n')
				++p;
		} else if (p[0] == '/' && p[1] == '*') {
			p = strstr(p + 2, "*/");
			if (!p)
				return NULL;
			++p;
		} else if (*p == '{') {
			++depth;
		} else if (*p == '}' && --depth == 0) {
			return p;
		}
	}
	return NULL;
}

static int enclose_prefab(const char *map, const char *source, const char *dir) {
	const char *end = world_end(source);
	if (!end)
		return -1;
	char scripts[MC_MAX_PATH], path[MC_MAX_PATH];
	mc_join_path(scripts, sizeof(scripts), dir, "scripts");
	mc_ensure_directory(scripts);
	mc_join_path(path, sizeof(path), scripts, "shaderlist.txt");
	const char list[] = "mc_preview\n";
	if (mc_write_file(path, list, sizeof(list) - 1) != 0)
		return -1;
	mc_join_path(path, sizeof(path), scripts, "mc_preview.shader");
	const char shader[] = "textures/mc_preview/nodraw\n{\nsurfaceparm nodraw\nsurfaceparm nolightmap\n}\n";
	if (mc_write_file(path, shader, sizeof(shader) - 1) != 0)
		return -1;

	/* shortcut: fixed preview room around the origin for standalone props; fit the room to map bounds for large prefabs. */
	FILE *file = fopen(map, "wb");
	if (!file)
		return -1;
	fwrite(source, 1, (size_t)(end - source), file);
	for (int axis = 0; axis < 3; ++axis) {
		for (int sign = 0; sign < 2; ++sign) {
			int lo[3] = {-1024,-1024,-1024}, hi[3] = {1024,1024,1024};
			lo[axis] = sign ? 1008 : -1024;
			hi[axis] = sign ? 1024 : -1008;
			int x = lo[0], y = lo[1], z = lo[2], X = hi[0], Y = hi[1], Z = hi[2];
			const int faces[6][3][3] = {
				{{x,y,z},{x,Y,z},{x,y,Z}}, {{X,y,z},{X,y,Z},{X,Y,z}},
				{{x,y,z},{x,y,Z},{X,y,z}}, {{x,Y,z},{X,Y,z},{x,Y,Z}},
				{{x,y,z},{X,y,z},{x,Y,z}}, {{x,y,Z},{x,Y,Z},{X,y,Z}},
			};
			fputs("\n{\nbrushDef\n{\n", file);
			for (int side = 0; side < 6; ++side) {
				for (int i = 0; i < 3; ++i)
					fprintf(file, "( %d %d %d ) ", faces[side][i][0], faces[side][i][1], faces[side][i][2]);
				fputs("( ( 1 0 0 ) ( 0 1 0 ) ) mc_preview/nodraw 0 0 0\n", file);
			}
			fputs("}\n}\n", file);
		}
	}
	fputs(end, file);
	fputs("\n{\n\"classname\" \"info_player_start\"\n\"origin\" \"800 800 0\"\n}\n", file);
	int failed = ferror(file);
	return fclose(file) != 0 || failed ? -1 : 0;
}

static int publish_preview(const char *dir, const char *output, mc_format_t format) {
	char glb[MC_MAX_PATH], gltf[MC_MAX_PATH];
	mc_join_path(glb, sizeof(glb), dir, "scene.glb");
	cgltf_options options = {0};
	cgltf_data *data = NULL;
	if (cgltf_parse_file(&options, glb, &data) != cgltf_result_success)
		return -1;
	const char *result = glb;
	int status = -1;
	if (data->file_type != cgltf_file_type_glb || !data->meshes_count ||
		data->buffers_count != 1 || data->buffers[0].uri || data->buffers[0].size > data->bin_size)
		goto done;
	if (format == MC_FMT_GLTF) {
		char *encoded = mc_b64_encode(data->bin, data->buffers[0].size);
		if (!encoded)
			goto done;
		const char prefix[] = "data:application/octet-stream;base64,";
		size_t length = strlen(encoded) + sizeof(prefix);
		char *uri = mc_malloc(length);
		snprintf(uri, length, "%s%s", prefix, encoded);
		free(encoded);
		data->buffers[0].uri = uri;
		mc_join_path(gltf, sizeof(gltf), dir, "scene.gltf");
		cgltf_size size = cgltf_write(&options, NULL, 0, data);
		char *json = mc_malloc(size);
		if (cgltf_write(&options, json, size, data) != size ||
			mc_write_file(gltf, json, size - 1) != 0) {
			free(json);
			goto done;
		}
		free(json);
		result = gltf;
	}
#ifdef _WIN32
	status = MoveFileExA(result, output, MOVEFILE_REPLACE_EXISTING) ? 0 : -1;
#else
	status = rename(result, output);
#endif
done:
	cgltf_free(data);
	return status;
}

int mc_preview_map(const char *input, const char *output, const char *q3map2, const char *game, const char *game_path,
				   const char *const *asset_roots) {
	char dir[MC_MAX_PATH], map[MC_MAX_PATH], bsp[MC_MAX_PATH], root[MC_MAX_PATH];
	size_t size;
	unsigned char *source = mc_read_file(input, &size);
	if (!source)
		return -1;
	if (preview_dir(dir, output) != 0) {
		free(source);
		MC_ERR("map preview: cannot create scratch directory beside %s\n", output);
		return -1;
	}

	mc_join_path(map, sizeof(map), dir, "scene.map");
	mc_join_path(bsp, sizeof(bsp), dir, "scene.bsp");
	mc_dirname(input, root, sizeof(root));
	if (!strcasecmp(mc_basename(root), "maps")) {
		char parent[MC_MAX_PATH];
		mc_dirname(root, parent, sizeof(parent));
		mc_q_strncpy(root, parent, sizeof(root));
	}
	if (!root[0])
		mc_q_strncpy(root, "/", sizeof(root));

	const char *args[96] = {q3map2, "-bsp", "-game", game, game_path ? "-fs_nomagicpath" : "-fs_nobasepath",
						   "-fs_nohomepath", "-threads", "2",
						   "-fs_pakpath", root, "-fs_pakpath", dir};
	size_t n = 12;
	if (game_path) {
		args[n++] = "-fs_basepath";
		args[n++] = game_path;
	}
	for (size_t i = 0; asset_roots && asset_roots[i] && n + 8 < sizeof(args)/sizeof(args[0]); ++i) {
		args[n++] = "-fs_pakpath";
		args[n++] = asset_roots[i];
	}
	args[n] = "-meta";
	args[n + 1] = "-leaktest";
	args[n + 2] = map;

	int status = -1;
	if (mc_write_file(map, source, size) != 0)
		goto done;
	int code = run_q3map2(args);
	if (code != 0 && code != 127 && code != -1) {
		MC_LOG("map preview: retrying as a standalone prefab\n");
		remove(bsp);
		if (enclose_prefab(map, (const char *)source, dir) != 0)
			goto done;
		code = run_q3map2(args);
	}
	if (code != 0)
		goto done;

	args[1] = "-convert";
	args[n] = "-format";
	args[n + 1] = "gltf";
	args[n + 2] = "-readbsp";
	args[n + 3] = bsp;
	if (run_q3map2(args) == 0)
		status = publish_preview(dir, output, mc_guess_format(output));
done:
	if (status != 0)
		MC_ERR("map preview: conversion failed (requires NetRadiant q3map2 with -format gltf)\n");
	clear_preview_dir(dir);
	free(source);
	return status;
}
