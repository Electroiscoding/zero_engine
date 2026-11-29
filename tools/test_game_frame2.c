#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include "zero_core.h"
#include "zero_memory.h"
#include "zero_math.h"
#include "zero_gl_defs.h"
#include "zero_platform.h"
#include "zero_gl_loader.h"
#include "zero_shader.h"
#include "zero_mesh.h"
#include "zero_image.h"
#include "zero_camera.h"
#include "zero_obj.h"
#include "zero_vehicle_physics.h"
#include "zero_race_camera.h"

extern void glClearColor(GLfloat r, GLfloat g, GLfloat b, GLfloat a);
extern void glClear(GLbitfield mask);
extern void glEnable(GLenum cap);
extern void glDisable(GLenum cap);
extern void glViewport(GLint x, GLint y, GLsizei w, GLsizei h);
extern GLenum glGetError(void);
extern void glReadPixels(GLint x, GLint y, GLsizei w, GLsizei h, GLenum format, GLenum type, void *pixels);

// Shaders from demo_race_game.c
#include "../examples/demo_race_game.c"

