/* Test stand-in for libGLESv2.so: swizzle settings are remembered and read back, never applied. */
#include <dlfcn.h>

static void *real(const char *name) {
  static void *library;
  if (!library) library = dlopen("libGLESv2.so.2", RTLD_NOW | RTLD_LOCAL);
  return library ? dlsym(library, name) : 0;
}

static int swizzle[4];

void glTexParameteri(unsigned target, unsigned name, int value) {
  if (name >= 0x8E42 && name <= 0x8E45) swizzle[name - 0x8E42] = value;
  else ((void (*)(unsigned, unsigned, int))real("glTexParameteri"))(target, name, value);
}
void glGetTexParameteriv(unsigned target, unsigned name, int *value) {
  if (name >= 0x8E42 && name <= 0x8E45) *value = swizzle[name - 0x8E42];
  else ((void (*)(unsigned, unsigned, int *))real("glGetTexParameteriv"))(target, name, value);
}
void glBindTexture(unsigned target, unsigned texture) {
  ((void (*)(unsigned, unsigned))real("glBindTexture"))(target, texture);
}
unsigned glGetError(void) { return ((unsigned (*)(void))real("glGetError"))(); }
void glGetIntegerv(unsigned name, int *value) {
  ((void (*)(unsigned, int *))real("glGetIntegerv"))(name, value);
}
