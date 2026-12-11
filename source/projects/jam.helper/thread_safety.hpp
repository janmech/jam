#pragma once

#include <mutex>


/// Clang Thread Safety Analysis (compile with -Wthread-safety).
/// The annotations tell the compiler which mutex guards which data and which functions must be
/// called with a mutex held. Clang then reports every access and every call without the lock.
/// Other compilers ignore the annotations: the code still compiles, just without the check.
///
/// Usage:
///     jam::Mutex _lock;
///     int  _value JAM_GUARDED_BY(_lock);          // only accessed with _lock held
///     void _changeLocked() JAM_REQUIRES(_lock);   // only called with _lock held
///
///     jam::MutexLock lock(this->_lock);           // holds _lock until the end of the scope
///
/// https://clang.llvm.org/docs/ThreadSafetyAnalysis.html

#if defined(__clang__)
#define JAM_THREAD_ANNOTATION(x) __attribute__((x))
#else
#define JAM_THREAD_ANNOTATION(x)
#endif

#define JAM_CAPABILITY(x)        JAM_THREAD_ANNOTATION(capability(x))
#define JAM_SCOPED_CAPABILITY    JAM_THREAD_ANNOTATION(scoped_lockable)
#define JAM_GUARDED_BY(x)        JAM_THREAD_ANNOTATION(guarded_by(x))
#define JAM_REQUIRES(...)        JAM_THREAD_ANNOTATION(requires_capability(__VA_ARGS__))
#define JAM_ACQUIRE(...)         JAM_THREAD_ANNOTATION(acquire_capability(__VA_ARGS__))
#define JAM_RELEASE(...)         JAM_THREAD_ANNOTATION(release_capability(__VA_ARGS__))


namespace jam {

/// std::mutex with annotations, so the analysis knows when it is locked
class JAM_CAPABILITY("mutex") Mutex {

    public:

        void lock() JAM_ACQUIRE() {
            this->_mutex.lock();
        }

        void unlock() JAM_RELEASE() {
            this->_mutex.unlock();
        }

    private:

        std::mutex _mutex;
};

/// Holds a Mutex until the end of the scope (like std::lock_guard)
class JAM_SCOPED_CAPABILITY MutexLock {

    public:

        explicit MutexLock(Mutex &mutex) JAM_ACQUIRE(mutex) : _mutex(mutex) {
            this->_mutex.lock();
        }

        ~MutexLock() JAM_RELEASE() {
            this->_mutex.unlock();
        }

        MutexLock(const MutexLock&) = delete;
        MutexLock& operator=(const MutexLock&) = delete;

    private:

        Mutex &_mutex;
};

} // namespace jam
