#pragma once
#include <cstdint>
#include <cstdio> // the UCRT declares unlink with CRT-specific linkage
int close(int fd);
int usleep(uint32_t us);
int fsync(int fd);
