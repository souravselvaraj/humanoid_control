// Minimal configuration files (D-026): INI-style text, no dependency.
//
//   # comment                     ; comment
//   [section]
//   key = 1.5                     number
//   key = true                    bool (true/false)
//   key = some text               string (trimmed)
//   key = 0.1 0.2 0.3             vector of numbers (whitespace separated)
//
// Keys are addressed as "section.key". Lookups of missing keys throw unless a default is given, so a
// misspelled key in code fails loudly; unused keys in a file are reported by unusedKeys() so a
// misspelled key in a file is detectable. Not for the real-time path (parsing allocates).
#pragma once

#include <Eigen/Core>

#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace hc::common {

class Config {
 public:
  Config() = default;
  static Config fromFile(const std::string& path) {
    std::ifstream f(path);
    if (!f) throw std::runtime_error("Config: cannot open " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    return fromString(ss.str(), path);
  }
  static Config fromString(const std::string& text, const std::string& origin = "<string>") {
    Config c;
    c.origin_ = origin;
    std::istringstream in(text);
    std::string line, section;
    int lineno = 0;
    while (std::getline(in, line)) {
      ++lineno;
      const auto hash = line.find_first_of("#;");
      if (hash != std::string::npos) line = line.substr(0, hash);
      line = trim(line);
      if (line.empty()) continue;
      if (line.front() == '[') {
        if (line.back() != ']') throw std::runtime_error(origin + ":" + std::to_string(lineno) + ": bad section header");
        section = trim(line.substr(1, line.size() - 2));
        continue;
      }
      const auto eq = line.find('=');
      if (eq == std::string::npos) throw std::runtime_error(origin + ":" + std::to_string(lineno) + ": expected key = value");
      const std::string key = (section.empty() ? "" : section + ".") + trim(line.substr(0, eq));
      c.values_[key] = trim(line.substr(eq + 1));
    }
    return c;
  }

  bool has(const std::string& key) const { return values_.count(key) > 0; }
  void set(const std::string& key, const std::string& value) { values_[key] = value; }
  // Overlay another configuration: its keys are added or replace ours (e.g. mpc.conf over wbc_weighted.conf).
  void merge(const Config& other) {
    for (const auto& [k, v] : other.values_) values_[k] = v;
  }

  std::string getString(const std::string& key) const { return raw(key); }
  std::string getString(const std::string& key, const std::string& def) const { return has(key) ? raw(key) : def; }
  double getDouble(const std::string& key) const { return toDouble(key, raw(key)); }
  double getDouble(const std::string& key, double def) const { return has(key) ? getDouble(key) : def; }
  int getInt(const std::string& key) const { return static_cast<int>(getDouble(key)); }
  int getInt(const std::string& key, int def) const { return has(key) ? getInt(key) : def; }
  bool getBool(const std::string& key) const {
    const std::string v = raw(key);
    if (v == "true" || v == "1") return true;
    if (v == "false" || v == "0") return false;
    throw std::runtime_error(origin_ + ": " + key + " is not a bool: " + v);
  }
  bool getBool(const std::string& key, bool def) const { return has(key) ? getBool(key) : def; }
  Eigen::VectorXd getVector(const std::string& key) const {
    std::istringstream in(raw(key));
    std::vector<double> v;
    std::string tok;
    while (in >> tok) v.push_back(toDouble(key, tok));
    return Eigen::Map<Eigen::VectorXd>(v.data(), static_cast<Eigen::Index>(v.size()));
  }
  // Keys present in the file that were never read (to catch misspelled keys).
  std::vector<std::string> unusedKeys() const {
    std::vector<std::string> u;
    for (const auto& [k, v] : values_)
      if (!used_.count(k)) u.push_back(k);
    return u;
  }
  // The whole configuration, one "key = value" per line (logged verbatim with every run).
  std::string dump() const {
    std::string s;
    for (const auto& [k, v] : values_) s += k + " = " + v + "\n";
    return s;
  }

 private:
  static std::string trim(const std::string& s) {
    const auto a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    const auto b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
  }
  const std::string& raw(const std::string& key) const {
    const auto it = values_.find(key);
    if (it == values_.end()) throw std::runtime_error(origin_ + ": missing key " + key);
    used_.insert(key);
    return it->second;
  }
  double toDouble(const std::string& key, const std::string& s) const {
    std::size_t pos = 0;
    double d = 0.0;
    try {
      d = std::stod(s, &pos);
    } catch (const std::exception&) {
      pos = 0;
    }
    if (pos != s.size() || s.empty()) throw std::runtime_error(origin_ + ": " + key + " is not a number: " + s);
    return d;
  }
  std::map<std::string, std::string> values_;
  mutable std::set<std::string> used_;
  std::string origin_;
};

}  // namespace hc::common
