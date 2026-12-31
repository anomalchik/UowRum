#include "../vision/threads.hpp"
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
using PoissonRecon::ThreadPool;

namespace {
void check(bool ok,const char* what) {
    if (!ok) { std::fprintf(stderr,"%s\n",what);std::exit(1); }
}
void cover(size_t count) {
    std::vector<std::atomic<int>> hits(count);
    std::atomic<bool> valid=true;
    ThreadPool::ParallelFor(5,5+count,[&](unsigned self,size_t i) {
        if (self>=ThreadPool::NumThreads()) valid=false;
        ++hits[i-5];
    });
    for (auto& h:hits) check(h==1,"An item was lost or repeated");
    check(valid,"Invalid thread number");
}
}

int main() {
    cover(1000); // without a crew everything runs in place
    for (int life=0;life<20;++life) {
        ThreadPool::Crew crew;
        for (size_t count:{0,1,2,3,7,100,5000}) cover(count);
        // Thousands of tiny jobs in a row, as in the slices of the octree.
        std::atomic<size_t> sum=0;
        for (int job=0;job<3000;++job) ThreadPool::ParallelFor(0,20,[&](unsigned,size_t i){sum+=i;});
        check(sum==3000*190,"Wrong sum of small jobs");
        std::atomic<int> nested=0;
        ThreadPool::ParallelFor(0,50,[&](unsigned self,size_t) {
            ThreadPool::ParallelFor(0,10,[&](unsigned inner,size_t){nested+=inner==self;});
        });
        check(nested==500,"Nested loop changed its thread");
        int a=0,b=0,c=0;
        ThreadPool::ParallelSections([&]{a=1;},[&]{b=2;},[&]{c=3;});
        check(a+b+c==6,"A section did not run");
        bool caught=false;
        try { ThreadPool::ParallelFor(0,1000,[](unsigned,size_t i){if (i==777) throw std::runtime_error("x");}); }
        catch (const std::runtime_error&) { caught=true; }
        check(caught,"Lost exception");
        cover(200); // still usable after a failure
    }
}
