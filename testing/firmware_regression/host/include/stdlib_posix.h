#pragma once
// POSIX functions the firmware gets from newlib.
#include <cstddef>
#define STDIN_FILENO 0
#define STDOUT_FILENO 1
int setenv(const char *name, const char *value, int overwrite);
void tzset_host(void);
ptrdiff_t read(int fd, void *buf, size_t count);
int mkdir(const char *path, int mode);
