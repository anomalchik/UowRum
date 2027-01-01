#pragma once
#include <algorithm>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace ur {
inline unsigned cores() { return std::max(1u,std::thread::hardware_concurrency()); }
// Large tasks of different length on their own threads. The first error stops the rest and is thrown by finish().
class Workers {
public:
    Workers(unsigned count,size_t waiting):limit(waiting) {
        for (unsigned i=0;i<std::max(1u,count);++i) threads.emplace_back([this]{work();});
    }
    Workers(const Workers&)=delete;
    Workers& operator=(const Workers&)=delete;
    ~Workers() {
        { std::lock_guard lock(mutex);stop=true;tasks.clear(); }
        wake.notify_all();
    }
    // Waits while too many tasks are queued: their data take memory.
    void add(std::function<void()> task) {
        std::unique_lock lock(mutex);
        room.wait(lock,[&]{return tasks.size()<limit || error;});
        if (error) std::rethrow_exception(error);
        tasks.push_back(std::move(task));
        wake.notify_one();
    }
    void finish() {
        std::unique_lock lock(mutex);
        room.wait(lock,[&]{return (tasks.empty() && !active) || (error && !active);});
        if (error) std::rethrow_exception(error);
    }
private:
    void work() {
        std::unique_lock lock(mutex);
        for (;;) {
            wake.wait(lock,[&]{return stop || (!tasks.empty() && !error);});
            if (stop) return;
            auto task=std::move(tasks.front());
            tasks.pop_front();
            ++active;
            room.notify_all();
            lock.unlock();
            std::exception_ptr failure;
            try { task(); } catch (...) { failure=std::current_exception(); }
            task=nullptr;
            lock.lock();
            if (failure && !error) error=failure;
            --active;
            room.notify_all();
        }
    }
    std::mutex mutex;
    std::condition_variable wake,room;
    std::deque<std::function<void()>> tasks;
    size_t limit;
    unsigned active=0;
    bool stop=false;
    std::exception_ptr error;
    std::vector<std::jthread> threads; // the last member: joined first
};
}
