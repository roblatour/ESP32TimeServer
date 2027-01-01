#pragma once
#include <cstdint>
struct dirent
{
    int d_ino;
    uint8_t d_type;
    char d_name[256];
};
typedef struct host_dir DIR;
DIR *opendir(const char *name);
struct dirent *readdir(DIR *pdir);
int closedir(DIR *pdir);
