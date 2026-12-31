#pragma once
// Bionic has no ftime; PoissonRecon only reads the seconds and milliseconds.
#include <time.h>
struct timeb { time_t time; unsigned short millitm; short timezone,dstflag; };
inline int ftime(timeb* t) {
    timespec now{};
    clock_gettime(CLOCK_REALTIME,&now);
    *t={now.tv_sec,(unsigned short)(now.tv_nsec/1000000),0,0};
    return 0;
}
