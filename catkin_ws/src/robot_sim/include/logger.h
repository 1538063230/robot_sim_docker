#ifndef _LOGGER_H_
#define _LOGGER_H_

#include <iostream>
#include <fstream>
#include <string>
#include <mutex>
#include <queue>
#include <thread>
#include <condition_variable>
#include <memory>
#include <sys/time.h>

enum LogLevel {
    DEBUG = 0,
    INFO = 1,
    WARN = 2,
    ERROR = 3
};

struct LogEntry {
    timeval tv;
    LogLevel level;
    std::string tag;
    std::string message;
    
    LogEntry(LogLevel lv, const std::string& t, const std::string& msg)
        : level(lv), tag(t), message(msg) {
        gettimeofday(&tv, nullptr);
    }
};

class Logger {
public:
    static Logger& instance();
    
    // 初始化日志系统
    bool init(const std::string& log_dir = "./logs", const std::string& process_name = "robot_sim");
    
    // 记录日志
    void log(LogLevel level, const std::string& tag, const std::string& message);
    
    // 便捷方法
    void debug(const std::string& tag, const std::string& message);
    void info(const std::string& tag, const std::string& message);
    void warn(const std::string& tag, const std::string& message);
    void error(const std::string& tag, const std::string& message);
    
    // 刷新缓冲区
    void flush();
    
    // 获取日志目录
    std::string getLogDir() const { return log_dir_; }
    
private:
    Logger();
    ~Logger();
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;
    
    void writerThread();
    std::string levelToString(LogLevel level);
    std::string getCurrentTime();
    void checkAndRotate();
    void rotateLog();
    
    std::string log_dir_;
    std::string current_file_;
    std::ofstream file_;
    std::mutex mutex_;
    std::thread* writer_thread_;
    std::queue<LogEntry> queue_;
    std::condition_variable cv_;
    bool running_;
    
    // 配置参数
    static constexpr size_t MAX_FILE_SIZE = 100 * 1024 * 1024;  // 100MB
    static constexpr size_t MAX_QUEUE_SIZE = 1000;
};

#define LOGD(tag, msg) Logger::instance().debug(tag, msg)
#define LOGI(tag, msg) Logger::instance().info(tag, msg)
#define LOGW(tag, msg) Logger::instance().warn(tag, msg)
#define LOGE(tag, msg) Logger::instance().error(tag, msg)

#endif
