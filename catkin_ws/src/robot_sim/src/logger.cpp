#include "logger.h"
#include <chrono>
#include <iomanip>
#include <sstream>
#include <sys/stat.h>
#include <dirent.h>
#include <algorithm>

Logger& Logger::instance() {
    static Logger instance_;
    return instance_;
}

Logger::Logger() 
    : writer_thread_(nullptr), running_(false) {
}

Logger::~Logger() {
    running_ = false;
    if (writer_thread_) {
        cv_.notify_all();
        writer_thread_->join();
        delete writer_thread_;
    }
    if (file_.is_open()) {
        file_.flush();
        file_.close();
    }
}

bool Logger::init(const std::string& log_dir, const std::string& process_name) {
    log_dir_ = log_dir;
    
    // 创建日志目录
    mkdir(log_dir_.c_str(), 0755);
    
    // 生成当前日志文件名
    time_t now = time(nullptr);
    tm* t = localtime(&now);
    char filename[128];
    char datetime[64];
    strftime(datetime, sizeof(datetime), "%Y%m%d_%H%M%S", t);
    strftime(filename, sizeof(filename), "%Y%m%d", t);
    
    std::ostringstream oss;
    oss << log_dir_ << "/" << process_name << "_" << filename << ".log";
    current_file_ = oss.str();
    
    file_.open(current_file_, std::ios::app);
    if (!file_.is_open()) {
        std::cerr << "Failed to open log file: " << current_file_ << std::endl;
        return false;
    }
    
    running_ = true;
    writer_thread_ = new std::thread(&Logger::writerThread, this);
    
    info("Logger", "Logger initialized, log dir: " + log_dir_);
    info("Logger", "Current log file: " + current_file_);
    
    return true;
}

void Logger::log(LogLevel level, const std::string& tag, const std::string& message) {
    if (!running_) return;
    
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.size() >= MAX_QUEUE_SIZE) {
            queue_.pop();  // 丢弃最旧的日志
        }
        queue_.emplace(level, tag, message);
    }
    cv_.notify_one();
}

void Logger::debug(const std::string& tag, const std::string& message) {
    log(DEBUG, tag, message);
}

void Logger::info(const std::string& tag, const std::string& message) {
    log(INFO, tag, message);
}

void Logger::warn(const std::string& tag, const std::string& message) {
    log(WARN, tag, message);
}

void Logger::error(const std::string& tag, const std::string& message) {
    log(ERROR, tag, message);
}

void Logger::flush() {
    std::lock_guard<std::mutex> lock(mutex_);
    while (!queue_.empty()) {
        LogEntry& entry = queue_.front();
        
        // 写入控制台
        std::cout << getCurrentTime() << " [" << levelToString(entry.level) << "] [" 
                  << entry.tag << "] " << entry.message << std::endl;
        
        // 写入文件
        if (file_.is_open()) {
            file_ << getCurrentTime() << " [" << levelToString(entry.level) << "] [" 
                  << entry.tag << "] " << entry.message << std::endl;
        }
        
        queue_.pop();
    }
    
    if (file_.is_open()) {
        file_.flush();
    }
}

void Logger::writerThread() {
    while (running_) {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait_for(lock, std::chrono::milliseconds(100), [this] { return !queue_.empty() || !running_; });
        
        while (!queue_.empty()) {
            LogEntry entry = std::move(queue_.front());
            queue_.pop();
            lock.unlock();
            
            // 写入控制台
            std::cout << getCurrentTime() << " [" << levelToString(entry.level) << "] [" 
                      << entry.tag << "] " << entry.message << std::endl;
            
            // 写入文件
            {
                std::lock_guard<std::mutex> file_lock(mutex_);
                if (file_.is_open()) {
                    file_ << getCurrentTime() << " [" << levelToString(entry.level) << "] [" 
                          << entry.tag << "] " << entry.message << std::endl;
                }
            }
            
            // 检查是否需要轮转
            checkAndRotate();
            
            lock.lock();
        }
        
        // 定期刷新
        {
            std::lock_guard<std::mutex> file_lock(mutex_);
            if (file_.is_open()) {
                file_.flush();
            }
        }
    }
    
    // 退出前刷新所有日志
    flush();
}

std::string Logger::levelToString(LogLevel level) {
    switch (level) {
        case DEBUG: return "DEBUG";
        case INFO:  return "INFO ";
        case WARN:  return "WARN ";
        case ERROR: return "ERROR";
        default:    return "UNKN ";
    }
}

std::string Logger::getCurrentTime() {
    timeval tv;
    gettimeofday(&tv, nullptr);
    
    tm* t = localtime(&tv.tv_sec);
    char buf[64];
    snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d.%03ld",
             t->tm_year + 1900, t->tm_mon + 1, t->tm_mday,
             t->tm_hour, t->tm_min, t->tm_sec, tv.tv_usec / 1000);
    return std::string(buf);
}

void Logger::checkAndRotate() {
    struct stat st;
    if (stat(current_file_.c_str(), &st) == 0) {
        if (st.st_size >= MAX_FILE_SIZE) {
            rotateLog();
        }
    }
}

void Logger::rotateLog() {
    if (file_.is_open()) {
        file_.close();
    }
    
    // 重命名旧文件
    time_t now = time(nullptr);
    tm* t = localtime(&now);
    char datetime[64];
    strftime(datetime, sizeof(datetime), "%Y%m%d_%H%M%S", t);
    
    std::ostringstream old_name, new_name;
    old_name << current_file_;
    new_name << log_dir_ << "/" << "archive_" << datetime << ".log";
    
    rename(old_name.str().c_str(), new_name.str().c_str());
    
    // 清理旧归档日志（保留最近10个）
    std::vector<std::pair<time_t, std::string>> archives;
    DIR* dir = opendir(log_dir_.c_str());
    if (dir) {
        struct dirent* entry;
        while ((entry = readdir(dir)) != nullptr) {
            std::string name = entry->d_name;
            if (name.find("archive_") == 0 && name.find(".log") != std::string::npos) {
                std::string full_path = log_dir_ + "/" + name;
                struct stat st;
                if (stat(full_path.c_str(), &st) == 0) {
                    archives.emplace_back(st.st_mtime, full_path);
                }
            }
        }
        closedir(dir);
    }
    
    // 按时间排序，删除最旧的
    if (archives.size() > 10) {
        std::sort(archives.begin(), archives.end());
        for (size_t i = 0; i < archives.size() - 10; ++i) {
            remove(archives[i].second.c_str());
        }
    }
    
    // 创建新文件
    time_t now2 = time(nullptr);
    tm* t2 = localtime(&now2);
    char filename[128];
    char date[64];
    strftime(date, sizeof(date), "%Y%m%d", t2);
    
    std::ostringstream oss;
    oss << log_dir_ << "/" << "robot_sim_" << date << ".log";
    current_file_ = oss.str();
    
    file_.open(current_file_, std::ios::app);
    
    // 写入轮转标记
    if (file_.is_open()) {
        file_ << "\n========== LOG ROTATED at " << datetime << " ==========\n";
        file_.flush();
    }
}
