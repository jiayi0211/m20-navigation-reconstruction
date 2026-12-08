// telemetry_collector.hpp
#ifndef TELEMETRY_COLLECTOR_HPP
#define TELEMETRY_COLLECTOR_HPP

#include <map>
#include <mutex>
#include <shared_mutex>
#include <sstream>
#include <string>
#include <variant>

// 定义 Value 支持的类型（新增了 size_t）
// 注意：C++不会自动将 size_t 转换为 int，必须显式声明
using TelemetryValue = std::variant<int, size_t, float, double, std::string, bool>;

class TelemetryCollector {
public:
  // 获取单例实例
  static TelemetryCollector& getInstance() {
    static TelemetryCollector instance;
    return instance;
  }

  // 添加数据的模板函数
  template <typename T> void add(const std::string& key, const T& value) {
    std::unique_lock<std::shared_mutex> lock(mutex_);
    data_map_[key] = value;
  }

  // 构建最终的 JSON 字符串
  std::string buildJson();

  // 清空内部数据
  void clear();

private:
  TelemetryCollector() = default;
  ~TelemetryCollector() = default;

  std::map<std::string, TelemetryValue> data_map_;
  mutable std::shared_mutex mutex_;
};

#endif // TELEMETRY_COLLECTOR_HPP
