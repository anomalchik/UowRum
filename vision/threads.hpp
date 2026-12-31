#pragma once
// Replaces MultiThreading.h of PoissonRecon, which starts new threads for every one of the many
// thousands of thin slices of the octree. Here the same threads wait for the next slice.
#define MULTI_THREADING_INCLUDED
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <exception>
#include <functional>
#include <future>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace PoissonRecon {
struct ThreadPool {
    using Work=std::function<void(unsigned,size_t)>;
    // Threads live as long as this object and inherit the priority of the thread that creates it.
    class Crew {
    public:
        Crew() {
            for (unsigned i=1;i<NumThreads();++i) threads.emplace_back([this,i]{wait(i);});
            crew=this;
        }
        Crew(const Crew&)=delete;
        Crew& operator=(const Crew&)=delete;
        ~Crew() {
            crew=nullptr;
            { std::lock_guard lock(mutex);stop=true;++job; }
            wake.notify_all();
        }
        void run(size_t count,size_t block,const Work& fn) {
            const size_t blocks=(count+block-1)/block;
            {
                std::lock_guard lock(mutex);
                work=&fn;total=count;size=block;next=0;error=nullptr;
                ++job;
            }
            if (blocks>=NumThreads()) wake.notify_all();
            else for (size_t i=1;i<blocks;++i) wake.notify_one();
            take(0,fn);
            std::unique_lock lock(mutex);
            // Threads that wake up too late have nothing to do here.
            work=nullptr;
            done.wait(lock,[&]{return !active;});
            if (error) std::rethrow_exception(error);
        }
    private:
        void take(unsigned self,const Work& fn) {
            const auto previous=inside;
            inside=int(self);
            try {
                for (size_t begin;(begin=next.fetch_add(size))<total;)
                    for (size_t i=begin,end=std::min(total,begin+size);i<end;++i) fn(self,i);
            } catch (...) {
                next=total;
                std::lock_guard lock(mutex);
                if (!error) error=std::current_exception();
            }
            inside=previous;
        }
        void wait(unsigned self) {
            for (size_t seen=0;;) {
                // The next slice usually follows at once: sleeping would cost more than its work.
                for (int spin=0;spin<200 && job==seen;++spin) std::this_thread::yield();
                std::unique_lock lock(mutex);
                wake.wait(lock,[&]{return job!=seen;});
                if (stop) return;
                seen=job;
                if (!work) continue;
                const auto& fn=*work;
                ++active;
                lock.unlock();
                take(self,fn);
                lock.lock();
                if (!--active) done.notify_one();
            }
        }
        std::mutex mutex;
        std::condition_variable wake,done;
        const Work* work=nullptr;
        std::atomic<size_t> job=0,next=0;
        size_t total=0,size=1;
        unsigned active=0;
        bool stop=false;
        std::exception_ptr error;
        std::vector<std::jthread> threads;
    };

    static unsigned NumThreads() { return std::max(1u,std::thread::hardware_concurrency()); }
    static void ParallelFor(size_t begin,size_t end,const Work& fn) {
        if (begin>=end) return;
        // Few items are often large ones, such as one per thread.
        run(end-begin,std::clamp<size_t>((end-begin)/(4*NumThreads()),1,128),[&](unsigned self,size_t i){fn(self,begin+i);});
    }
    template<class... Fns> static void ParallelSections(const Fns&... fns) {
        const std::function<void()> all[]{fns...};
        run(sizeof...(Fns),1,[&](unsigned,size_t i){all[i]();});
    }
private:
    static void run(size_t count,size_t block,const Work& fn) {
        if (crew && inside<0 && count>1) return crew->run(count,block,fn);
        for (size_t i=0;i<count;++i) fn(unsigned(std::max(0,inside)),i);
    }
    inline static Crew* crew=nullptr;
    inline static thread_local int inside=-1;
};
}
