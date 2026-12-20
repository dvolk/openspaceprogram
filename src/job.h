// job.h -- a single-worker background job runner. A job's BODY runs off-thread
// (pure math over a snapshot) and RETURNS a main-thread continuation; poll() runs
// that on the main thread. The worker never touches shared game state.

#pragma once

#include <algorithm>
#include <cassert>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

/* Priority band (#1657): Terrain posts px_width (m/px, terrain.cpp) so the camera's own patch
   runs first, and that reaches ~1e6. An interactive request -- the surface map the player just
   opened -- posts this and must not queue behind a boot's worth of streaming. */
inline constexpr double kPrioInteractive = 1e9;

class JobRunner {
public:
    JobRunner() : worker_(&JobRunner::run, this) {}

    JobRunner(const JobRunner &) = delete;
    JobRunner &operator=(const JobRunner &) = delete;

    // The worker is joined (draining any queued jobs) on destruction.
    ~JobRunner() { join(); }

    // Enqueue a job. `body` runs OFF the main thread and RETURNS the main-thread
    // continuation; it must be pure (snapshot inputs only). `priority` reorders
    // the queue (highest first, FIFO among equals); a NaN priority is REFUSED at
    // the post -- NaN in a comparator breaks the heap's strict-weak ordering (UB).
    template <class Body>
    void post(const std::string &label, Body &&body, double priority = 0.0) {
        // Refused here rather than clamped: the caller that COMPUTED the NaN is the
        // one to find, and asserts are live in every build this project makes.
        assert(!std::isnan(priority));
        std::function<std::function<void()>()> fn(std::forward<Body>(body));
        if(sync_) { runInline(fn, label); return; }
        {
            std::lock_guard<std::mutex> lk(mu_);
            // A heap over a deque, not std::priority_queue: run() MOVES the top
            // task out, and priority_queue::top() only gives a const reference.
            tasks_.push_back(Task{label, std::move(fn), priority, ++seq_});
            std::push_heap(tasks_.begin(), tasks_.end(), UrgentFirst());
            in_flight_++;
        }
        cv_.notify_one();
    }

    // Main thread, once per frame: run finished jobs' continuations and
    // return the label of the job still running ("" when idle).
    std::string poll();

    // True while any posted job has not fully landed.
    bool busy() const;

    // True once abort()/join() has asked the worker to stop. A long body should
    // check between its steps: abort() drops QUEUED jobs but still joins the
    // in-flight one, so an uncancellable body stalls the caller (load, exit)
    // for its whole remaining runtime. Safe from the worker.
    bool stopping() const;

    // Block until every posted job has finished. Idempotent (the dtor joins too).
    void join();

    // Discard QUEUED jobs and stop (wait only for the in-flight job so it
    // finishes reading its snapshot). Idempotent. Use at hard shutdown.
    void abort();

    // Recreate the worker after abort()/join(). A no-op while running.
    void restart();

    // Run bodies on the CALLER's thread; the worker stays idle. For --sim-steps
    // runs, where a job's wall-clock arrival is a fiction -- a pinned run spends
    // 8 s of sim in ~2 s of wall and a worker bake never lands (#1483, #1538).
    void setSync(bool on) { sync_ = on; }

private:
    void run();
    void runInline(std::function<std::function<void()>()> &body,
                   const std::string &label);

    struct Task {
        std::string label;
        std::function<std::function<void()>()> body;
        double priority;      // higher runs first
        unsigned long seq;    // posting order: the FIFO tie-break
    };
    // Heap comparator: "a sorts before b" means a is LESS urgent, so the front
    // is highest priority and, among equals, the earliest posted.
    struct UrgentFirst {
        bool operator()(const Task &a, const Task &b) const {
            if(a.priority != b.priority) { return a.priority < b.priority; }
            return a.seq > b.seq;
        }
    };
    struct Done {
        std::function<void()> apply;
    };

    // State first, the worker thread LAST: members initialize in DECLARATION
    // order and the std::thread ctor starts immediately -- a worker_ declared
    // earlier lets run() lock mu_ before its ctor ran (EOWNERDEAD at load).
    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::deque<Task> tasks_;   // a heap under UrgentFirst (see post())
    std::deque<Done> done_;
    std::string current_ = "";   // the running job's label ("" when idle)
    int in_flight_ = 0;          // posted but not yet applied
    unsigned long seq_ = 0;      // post counter
    bool stop_ = false;
    bool sync_ = false;          // bodies on the caller's thread (see setSync)
    std::thread worker_;
};

// Sync mode (setSync): the body runs on the posting thread and its continuation
// waits in done_ for the next poll(). Header-inline because post() is a header
// template: job.o would otherwise have to join 8 unit-test links (#1483).
inline void JobRunner::runInline(std::function<std::function<void()>()> &body,
                                 const std::string &label) {
    std::function<void()> apply;
    try {
        apply = body();
    } catch(const std::exception &e) {
        // Say what threw (a silent swallow reads as a stuck job).
        printf("[job-throw] %s: %s\n", label.c_str(), e.what());
        apply = nullptr;
    } catch(...) {
        printf("[job-throw] %s: unknown exception\n", label.c_str());
        apply = nullptr;
    }
    std::lock_guard<std::mutex> lk(mu_);
    in_flight_++;                 // posted, not landed: poll() still owes it
    done_.push_back(Done{std::move(apply)});
    current_ = label;
}
