// ==============================================================================
// AUTOSAR ARA::COM ZERO-COPY SHARED MEMORY IPC
// Architecture: Lock-free Seqlock (Single Producer / Multi-Consumer)
// Platform: Cross-platform (Windows Win32 SHM & POSIX shm_open)
// ==============================================================================

#pragma once

#include <cstdint>
#include <cerrno>
#include <atomic>
#include <cstring>
#include <string>
#include <chrono>
#include <thread>
#include <memory>
#include <iostream>

#ifdef _WIN32
  #define WIN32_LEAN_AND_MEAN
  #include <windows.h>
#else
  #include <sys/mman.h>
  #include <sys/stat.h>
  #include <fcntl.h>
  #include <unistd.h>
#endif

#include "common/autosar_types.hpp"

namespace av::ipc {

inline uint64_t get_current_time_ns() {
    auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
}

template <typename T>
struct SharedMemoryBuffer {
    std::atomic<uint32_t> write_seq{0};
    std::atomic<uint64_t> timestamp_ns{0};
    T data;
    std::atomic<uint32_t> read_seq{0};
};

template <typename T>
class AraComPort {
public:
    AraComPort(const std::string& port_name, bool is_producer)
        : port_name_(port_name), is_producer_(is_producer) {
        init_shm();
    }

    ~AraComPort() {
        cleanup();
    }

    // Ghi dữ liệu non-blocking (Provided Port) theo giao thức Seqlock (s+1 lẻ khi ghi, s+2 chẵn khi xong)
    void write(const T& val) {
        if (!shm_ptr_) return;
        uint32_t s = seq_counter_;
        shm_ptr_->write_seq.store(s + 1, std::memory_order_release);
        std::atomic_thread_fence(std::memory_order_acq_rel);
        shm_ptr_->timestamp_ns.store(get_current_time_ns(), std::memory_order_relaxed);
        std::memcpy(&(shm_ptr_->data), &val, sizeof(T));
        std::atomic_thread_fence(std::memory_order_release);
        shm_ptr_->read_seq.store(s + 2, std::memory_order_release);
        shm_ptr_->write_seq.store(s + 2, std::memory_order_release);
        seq_counter_ = s + 2;
    }

    // Đọc non-blocking mẫu mới nhất (Required Port) với vòng lặp kiểm tra torn-read Seqlock
    bool read(T& out_val, uint64_t* out_timestamp_ns = nullptr) {
        if (!shm_ptr_) return false;
        for (int attempt = 0; attempt < 10; ++attempt) {
            uint32_t s1 = shm_ptr_->write_seq.load(std::memory_order_acquire);
            if (s1 == 0) return false; // Chưa có dữ liệu
            if ((s1 & 1u) != 0u) {
                continue; // Producer đang ghi dở
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            uint64_t ts = shm_ptr_->timestamp_ns.load(std::memory_order_relaxed);
            std::memcpy(&out_val, &(shm_ptr_->data), sizeof(T));
            std::atomic_thread_fence(std::memory_order_acquire);
            uint32_t s2 = shm_ptr_->write_seq.load(std::memory_order_acquire);
            if (s1 == s2) {
                if (out_timestamp_ns) {
                    *out_timestamp_ns = ts;
                }
                return true;
            }
        }
        return false;
    }

    bool is_valid() const { return shm_ptr_ != nullptr; }

private:
    void init_shm() {
        size_t alloc_size = sizeof(SharedMemoryBuffer<T>);
#ifdef _WIN32
        bool created_new = false;
        std::string win_name = "Global\\AV_ARA_" + port_name_;
        shm_handle_ = CreateFileMappingA(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0, (DWORD)alloc_size, win_name.c_str());
        if (!shm_handle_) {
            win_name = "Local\\AV_ARA_" + port_name_;
            shm_handle_ = CreateFileMappingA(INVALID_HANDLE_VALUE, NULL, PAGE_READWRITE, 0, (DWORD)alloc_size, win_name.c_str());
        }
        if (shm_handle_) {
            created_new = (GetLastError() != ERROR_ALREADY_EXISTS);
            shm_ptr_ = static_cast<SharedMemoryBuffer<T>*>(MapViewOfFile(shm_handle_, FILE_MAP_ALL_ACCESS, 0, 0, alloc_size));
            if (shm_ptr_) {
                if (created_new) {
                    std::memset(shm_ptr_, 0, alloc_size);
                } else if (is_producer_) {
                    uint32_t cur_seq = shm_ptr_->write_seq.load(std::memory_order_acquire);
                    seq_counter_ = (cur_seq + 1u) & ~1u;
                }
            }
        }
#else
        std::string posix_name = "/av_ara_" + port_name_;
        bool created_new = false;
        // Tạo atomic bằng O_CREAT | O_EXCL trước để không phụ thuộc thứ tự khởi động tiến trình
        shm_fd_ = shm_open(posix_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0666);
        if (shm_fd_ >= 0) {
            created_new = true;
            if (ftruncate(shm_fd_, alloc_size) != 0) {
                close(shm_fd_);
                shm_fd_ = -1;
            }
        } else if (errno == EEXIST) {
            shm_fd_ = shm_open(posix_name.c_str(), O_RDWR, 0666);
            if (shm_fd_ >= 0) {
                struct stat st{};
                for (int wait_i = 0; wait_i < 50; ++wait_i) {
                    if (fstat(shm_fd_, &st) == 0 && static_cast<size_t>(st.st_size) >= alloc_size) {
                        break;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                if (fstat(shm_fd_, &st) == 0 && static_cast<size_t>(st.st_size) < alloc_size) {
                    if (ftruncate(shm_fd_, alloc_size) != 0) {
                        close(shm_fd_);
                        shm_fd_ = -1;
                    }
                }
            }
        }
        if (shm_fd_ >= 0) {
            void* addr = mmap(NULL, alloc_size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd_, 0);
            if (addr != MAP_FAILED) {
                shm_ptr_ = static_cast<SharedMemoryBuffer<T>*>(addr);
                if (created_new) {
                    std::memset(shm_ptr_, 0, alloc_size);
                } else if (is_producer_) {
                    uint32_t cur_seq = shm_ptr_->write_seq.load(std::memory_order_acquire);
                    seq_counter_ = (cur_seq + 1u) & ~1u;
                }
            }
        }
#endif
        if (!shm_ptr_) {
            if (is_producer_) {
                // Chỉ Producer mới được phép cấp phát heap fallback cho test đơn tiến trình
                heap_fallback_ = std::make_unique<SharedMemoryBuffer<T>>();
                shm_ptr_ = heap_fallback_.get();
                std::memset(shm_ptr_, 0, alloc_size);
            } else {
                std::cerr << "[ARA::COM SHM] LỖI: Không thể mở vùng nhớ dùng chung '"
                          << port_name_ << "' (Producer chưa sẵn sàng)." << std::endl;
            }
        }
    }

    void cleanup() {
#ifdef _WIN32
        if (shm_ptr_ && !heap_fallback_) {
            UnmapViewOfFile(shm_ptr_);
            shm_ptr_ = nullptr;
        }
        if (shm_handle_) {
            CloseHandle(shm_handle_);
            shm_handle_ = nullptr;
        }
#else
        if (shm_ptr_ && !heap_fallback_) {
            munmap(shm_ptr_, sizeof(SharedMemoryBuffer<T>));
            shm_ptr_ = nullptr;
        }
        if (shm_fd_ >= 0) {
            close(shm_fd_);
            shm_fd_ = -1;
        }
        if (is_producer_) {
            std::string posix_name = "/av_ara_" + port_name_;
            shm_unlink(posix_name.c_str());
        }
#endif
    }

    std::string port_name_;
    bool is_producer_{false};
    SharedMemoryBuffer<T>* shm_ptr_{nullptr};
    std::unique_ptr<SharedMemoryBuffer<T>> heap_fallback_;
    uint32_t seq_counter_{0};

#ifdef _WIN32
    HANDLE shm_handle_{NULL};
#else
    int shm_fd_{-1};
#endif
};

} // namespace av::ipc
