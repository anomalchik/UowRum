#pragma once
#include <algorithm>
#include <cstddef>
#include <functional>

namespace ur {
// A subtask reports a fraction of its own work. Callbacks may run on worker threads.
struct Progress {
    std::function<void(double)> notify;
    double begin=0,end=1;
    void operator()(double fraction) const {
        if (notify) notify(begin+(end-begin)*std::clamp(fraction,0.,1.));
    }
    void count(size_t done,size_t total) const {
        if (total) (*this)(double(done)/total);
    }
    Progress range(double from,double to) const {
        return {notify,begin+(end-begin)*from,begin+(end-begin)*to};
    }
};
}
