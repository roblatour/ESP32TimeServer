#pragma once
#include <ctime>
#include <sys/types.h>
typedef long suseconds_t;
struct timeval
{
    long long tv_sec;
    suseconds_t tv_usec;
};
struct timezone;
int gettimeofday(struct timeval *tv, void *tz);
int settimeofday(const struct timeval *tv, const struct timezone *tz);
typedef int clockid_t;
#define CLOCK_REALTIME ((clockid_t)1)
#define CLOCK_MONOTONIC ((clockid_t)4)
int clock_gettime(clockid_t clock_id, struct timespec *tp);
int clock_settime(clockid_t clock_id, const struct timespec *tp);
inline struct tm *gmtime_r(const time_t *timer, struct tm *result)
{
    return gmtime_s(result, timer) == 0 ? result : nullptr;
}
int adjtime(const struct timeval *delta, struct timeval *outdelta);
inline struct tm *localtime_r(const time_t *timer, struct tm *result)
{
    return localtime_s(result, timer) == 0 ? result : nullptr;
}
inline time_t timegm(struct tm *tm)
{
    return _mkgmtime(tm);
}

