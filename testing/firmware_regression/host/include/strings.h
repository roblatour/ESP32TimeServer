#pragma once
#include <cstring>
inline int strcasecmp(const char *a, const char *b) { return _stricmp(a, b); }
inline int strncasecmp(const char *a, const char *b, size_t n) { return _strnicmp(a, b, n); }
